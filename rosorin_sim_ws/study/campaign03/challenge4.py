"""Same bidirectional mission as B3; use the integrated V4 stack and 10 cm release."""
import math
import os

from nav import campaign, fleet_frontier
from nav.faster_frontier import install, ranked_groups
from study.campaign03 import challenge2
from study.campaign03.challenge3 import Crossing, position

LIMIT_M=.10


class StrictCrossing(Crossing):
    def step(self,t,states,grids,pending,send,log,*,drain=False):
        if self.issued_crossing and not drain and not self.failed:
            i,seq,goal=self.issued_crossing
            s=states[i]
            if s['seq']==seq and s['status']=='succeeded':
                error=math.dist(position(self.starts,states,i),goal)
                log.append([t,i,'position_check',seq,error,LIMIT_M])
                if error>LIMIT_M:
                    return 'unconfirmed_position'
        return super().step(t,states,grids,pending,send,log,drain=drain)


if __name__=='__main__':
    if os.environ.get('ROSORIN_FLEET_STOP')!='1' or os.environ.get('ROSORIN_SIM_CONTROL')!='fresh':
        raise SystemExit('Require fresh control and the 05 SLAM + deskew bundle')
    install()
    if fleet_frontier.FleetAudit.ranked_groups is not ranked_groups:
        raise RuntimeError('Missing accelerated frontier installer')
    fleet_frontier.Explorer=StrictCrossing
    original=campaign.setup

    def setup(out,args):
        if not args.wmm:
            raise ValueError('V4 challenge requires --wmm')
        args.passage='observed-bidirectional-v4'
        args.release_m=LIMIT_M
        args.frontier='stand-off'
        args.accelerated=True
        return original(out,args)

    campaign.setup=setup
    # Uses the same nav.recovery.Traffic and receipt-only introductory goals.
    challenge2.main()
