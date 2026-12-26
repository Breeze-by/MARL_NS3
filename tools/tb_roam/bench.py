"""Serial ns-3 replay of a closed real order. Does not start ROS or Gazebo."""
import argparse
import json
from unittest.mock import patch

from tools.tb_wifi import calibrate, threshold
from .build import BUILD, WORKER


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('task',help='Closed native Wi-Fi order with G45 or longer captures')
    cli.add_argument('--name',help='New replay directory under the build bench')
    args = cli.parse_args()
    root = BUILD/'bench'/(args.name or args.task)
    root.mkdir(parents=True)
    slot,batches = threshold.prepare(args.task,end=45*threshold.NS)
    with patch.object(calibrate,'WORKER',WORKER):
        for mode in ('dual','roam'):
            directory = root/mode
            stats = calibrate.run(directory,'replay:'+mode,slot['physics_seed'],slot['session'],batches)
            if stats['received']!=stats['offered'] or not json.loads(
                    (directory/'summary.json').read_bytes())['clean']:
                raise ValueError(f'{mode}: TCP did not recover in the allowed replay interval')


if __name__=='__main__':
    main()
