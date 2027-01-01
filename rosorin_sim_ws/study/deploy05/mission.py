"""V4 deployment experiment. Use the normal V4 entrance for the unchanged reference."""
import argparse
import os
import json
from pathlib import Path
from nav import campaign, fleet, fleet_frontier, traffic
from nav.faster_frontier import install
from nav.reobserve import Explorer
from nav.free_traffic import Traffic


def configure():
    os.environ['ROSORIN_PLAN_TIME']='1'
    install()
    if os.environ.get('ROSORIN_RELOCATE')=='1':
        from nav import finish
        finish.TURN_RADIUS=finish.rotation_envelope()
    if os.environ.get('ROSORIN_REFRESH')=='1':
        if os.environ.get('ROSORIN_EARLY')=='1':
            from nav.early_review import Explorer as RefreshExplorer
        else:
            from nav.finish_refresh import Explorer as RefreshExplorer
        RefreshExplorer.shared_clearance=os.environ.get('ROSORIN_SHARED_TURN')=='1'
        fleet_frontier.Explorer=RefreshExplorer
        # Search farther back on the observed free side, retaining all LOS and path tests.
        fleet_frontier.FleetAudit.observation_radius=.50
    elif os.environ.get('ROSORIN_JOINT')=='1':
        from nav.mission_finish import Explorer as JointExplorer
        fleet_frontier.Explorer=JointExplorer
    elif os.environ.get('ROSORIN_CONFLICT')=='1':
        from study.deploy05 import conflict
        fleet_frontier.Explorer=conflict.Explorer
    elif os.environ.get('ROSORIN_RELOCATE')=='1':
        from nav.seed_recovery import Explorer as Relocate
        fleet_frontier.Explorer=Relocate
    else:
        fleet_frontier.Explorer=Explorer
    traffic.Traffic=Traffic


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--map',choices='xzwb',required=True)
    p.add_argument('--seed',type=int,required=True)
    p.add_argument('--wifi-seed',type=int,required=True)
    p.add_argument('--out',required=True)
    p.add_argument('--budget',type=int,default=120)
    p.add_argument('--profile',default='nominal',choices='nominal rough mild dynamic crossing combo offset traction angle'.split())
    p.add_argument('--field',action='store_true')
    p.add_argument('--joint',action='store_true')
    p.add_argument('--shared-turn',action='store_true',default=argparse.SUPPRESS)
    p.add_argument('--early',action='store_true',default=argparse.SUPPRESS)
    p.add_argument('--refresh',action='store_true',default=argparse.SUPPRESS)
    p.add_argument('--radio-test',choices=['coupled','uncoupled'])
    p.add_argument('--stall-ms',type=int,default=0)
    p.add_argument('--sil',action='store_true')
    p.add_argument('--repair',action='store_true')
    p.add_argument('--calibrated',action='store_true')
    p.add_argument('--fault',default='none',choices='none isolate brief blackout pause repeat restart compact'.split())
    p.set_defaults(mode='explore',solver='sor0.9',rate=1.,wmm=True,accelerated=True,
                   frontier='stand-off',recovery='free-traffic',finish='acknowledged')
    args=p.parse_args()
    if getattr(args,'refresh',False):
        if not args.joint or args.radio_test:
            p.error('Refresh requires the integrated deployment configuration')
        os.environ['ROSORIN_REFRESH']='1'
        if getattr(args,'shared_turn',False):
            os.environ['ROSORIN_SHARED_TURN']='1'
        if getattr(args,'early',False):
            os.environ['ROSORIN_EARLY']='1'
        # Partition this job's own CPU set before ROS or Gazebo is started.
        available=sorted(os.sched_getaffinity(0))
        args.observation_radius_m=.50
        args.karto_fast=os.getenv('ROSORIN_KARTO_FAST')=='1'
        args.idle_body_goal_clearance_m=traffic.GAP+.10
        if os.getenv('ROSORIN_SMEAR')=='1':
            args.controller_pool=available
            args.karto_smear=True
        else:
            args.control_cpus=available[-3:]
            os.environ['ROSORIN_CONTROL_CPUS']=','.join(map(str,args.control_cpus))
            os.sched_setaffinity(0,available[:-3])
    if args.joint:
        if not args.sil or not args.field or not args.repair or args.map=='b':
            p.error('The joint deployment requires --sil --field --repair')
        if not args.radio_test:
            os.environ['ROSORIN_JOINT']='1'
            args.finish='frontier_refresh' if getattr(args,'refresh',False) else 'frontier_audit'
        args.local_hz=40 if not args.radio_test else 5
        args.sync=args.radio_test!='uncoupled'
        args.snapshot=os.getenv('ROSORIN_SLAM_SNAPSHOT')=='1'
    if args.map=='b':
        os.environ['ROSORIN_CONFLICT']='1'
    if args.calibrated:
        fixtures={('x',1391281982,'angle'):'static.q99gwqyr',
                  ('x',1391281982,'rough'):'static.q99gwqyr',
                  ('x',71534318,'mild'):'mild-x2',('w',434091983,'combo'):'combo-w3'}
        key=(args.map,args.seed,args.profile)
        if key not in fixtures:
            p.error('No independent mounting calibration for this fixture')
        args.calibration=fixtures[key]
        path=Path(__file__).parent/'calibration'/args.calibration/'lidar-yaw.json'
        args.lidar_yaw=json.loads(path.read_text())
    if args.repair:
        if not args.sil or (args.fault!='none' and not args.joint) or args.map=='b':
            p.error('Buffered retest uses isolated ordinary exploration')
        os.environ['ROSORIN_RELOCATE']='1'
    args.reposition=True
    args.target_spacing_m=1.0
    args.prompt_radio=args.sil
    args.estimate_bias=not args.sil
    if args.sil:
        os.environ["ROSORIN_FIXED_GYRO"]="1"
    if os.environ.get('ROSORIN_FLEET_STOP')!='1' or os.environ.get('ROSORIN_SIM_CONTROL')!='fresh':
        p.error('Use the V4 overlay')
    args.moving_guard=args.field or args.profile in ('dynamic','crossing','combo')
    args.edge_check=args.moving_guard
    if args.moving_guard:
        os.environ['ROSORIN_MOVING_GUARD']='1'
        os.environ['ROSORIN_MOVING_EDGES']='1'
    configure()
    from nav import finish
    args.turn_radius_m=finish.TURN_RADIUS
    original=campaign.setup
    def setup(out,args):
        if args.map=='b':
            from study.deploy05 import conflict
            return conflict.setup(out,args)
        starts=original(out,args)
        if args.profile=='offset':
            from .offset import apply
            apply(out,args)
        elif args.profile!='nominal':
            from study.deploy05.perturb import apply
            apply(out,args)
        if args.joint and args.sync:
            from study.deploy06 import sync
            sync.install(out)
        return starts
    campaign.setup=setup
    if args.sil:
        os.environ["ROSORIN_RECONNECT"]="1"
        from study.deploy05.sil import run
    else:
        run=fleet.run
    fleet.launch(args,runner=run)


if __name__=='__main__':
    main()
