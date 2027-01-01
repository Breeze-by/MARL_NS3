"""One process-scoped entry for the final comparison, with no changes to other arms."""
import os
import runpy
import sys
from nav import campaign, traffic
from nav.faster_frontier import install
from nav.recovery import Traffic


def main():
    local20='--local20' in sys.argv
    if local20:
        sys.argv.remove('--local20')
        os.environ['ROSORIN_LOCAL20']='1'
    refresh='--refresh' in sys.argv
    if refresh:
        sys.argv.remove('--refresh')
        Traffic.recheck=True
    control='--radial' in sys.argv
    if control:
        sys.argv.remove('--radial')
    original=campaign.setup
    def prepare(out,args):
        args.frontier='radial-control' if control else 'stand-off'
        args.recovery='observed-retreat-v3'
        args.accelerated=True
        if refresh:
            args.refresh=True
        if local20:
            args.local_costmap_hz=20
        return original(out,args)
    campaign.setup=prepare
    traffic.Traffic=Traffic
    install()
    runpy.run_module('study.campaign03.width_control' if control else 'nav.fleet',run_name='__main__')


if __name__=='__main__':
    main()
