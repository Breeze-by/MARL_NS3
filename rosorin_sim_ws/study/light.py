"""Timed light/compact Wi-Fi trials on ROSOrin. Choose 1 or 5 s on plan only.

python3 -B -m study.light --task NAME --arm good --profile light --period-s 5 \
    plan --case x1f1a2 1391281982 SESSION --reuse-build tbd2001
python3 -B -m study.light --task NAME --arm good run
"""
import argparse
import sys
from unittest.mock import patch

import team
from tools.tb_light import __main__ as light


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--period-s', type=int, choices=(1, 5), help='Required when planning')
    args, rest = parser.parse_known_args()
    if ('plan' in rest) != (args.period_s is not None):
        parser.error('Specify --period-s only when planning, then use the sealed period')

    with team.platform(), patch.object(sys, 'argv', [sys.argv[0], *rest]):
        if args.period_s == 5:
            # Use the original 5 s gateway, clock, motion and TTL. No tb_rate overlay.
            profile, native, _ = light.arguments(rest)
            return light.launch(profile, native)
        # New 1 s plans and all run/archive requests use the upstream entry.
        # Its sealed_grid also selects the historical 5 s path for --evaluate.
        return light.main()


if __name__ == '__main__':
    main()
