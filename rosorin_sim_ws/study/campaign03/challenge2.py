"""Same initial challenge and radio as challenge.py with shared recovery v3."""
from nav import campaign, scenes, traffic
from nav.recovery import Traffic
from study.campaign03 import challenge


def main():
    # Install only in this process. Load the B calibration before setup.
    original=campaign.setup
    def setup(out,args):
        args.recovery='observed-retreat-v3'
        campaign.scene=scenes.scene
        return original(out,args)

    campaign.setup=setup
    traffic.Traffic=Traffic
    challenge.main()


if __name__=='__main__':
    main()
