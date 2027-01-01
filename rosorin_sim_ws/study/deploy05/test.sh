#!/bin/bash
set -eu
# Each allocator test installs its F1 adapter before its first Explorer.
python3 -B -m unittest nav.free_traffic_test nav.traffic_test nav.guard_test nav.finish_test study.deploy05.test_reconnect study.deploy05.perturb_test
python3 -B -m nav.faster_frontier_test
python3 -B -m unittest nav.seed_recovery_test
