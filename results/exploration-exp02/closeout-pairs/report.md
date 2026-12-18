# EXP-02 paired closeout

Prior and closeout seeds are shown separately. Case qualification, verified action outcomes, and observed resource exposure use separate counts. Native-contact eligibility bounds negative claims about the recorded physics stream. Partial streams can still show positive events.

| Cohort / scenario | Scope | Eligible cases / planned | All goals succeeded / eligible | Nominal users observed / eligible | Eligible pairs / planned |
| --- | --- | ---: | ---: | ---: | ---: |
| prior/intersection | monitored | 2/2 | 1/2 | 2/2 | 1/1 |
| prior/intersection | native | 1/2 | 1/1 | 1/1 | 0/1 |
| prior/corridor | monitored | 2/2 | 0/2 | 2/2 | 1/1 |
| prior/corridor | native | 2/2 | 0/2 | 2/2 | 1/1 |
| closeout/intersection | monitored | 1/4 | 0/1 | 1/1 | 0/2 |
| closeout/intersection | native | 1/4 | 0/1 | 1/1 | 0/2 |
| closeout/corridor | monitored | 1/4 | 0/1 | 1/1 | 0/2 |
| closeout/corridor | native | 1/4 | 0/1 | 1/1 | 0/2 |

![Observed resource overlap and minimum oriented chassis clearance by pair](comparison.png)

## Same-seed comparisons

Resource overlap is simultaneous footprint occupancy of the declared region. The chassis gap uses the oriented base footprint. An unresolved exit means the last observed occupancy has no subsequent exit witness. Goal schedules can differ across arms.

| Pair and seed (physics / network) | Arm and selected case | Closure | ROS / native scope | Accepted / scheduled | Succeeded / scheduled | Observed occupants | Focus-pair overlap (s) | Min center / base gap (m) | Measured path tb1 / tb2 / tb3 (m) | Last exit G |
| --- | --- | --- | --- | ---: | ---: | --- | ---: | ---: | ---: | --- |
| prior/intersection 1008832943 / 818420037 | simultaneous · s01sv4r01 | QUALIFIED_WINDOW | eligible / ineligible (0 robot-pair events recorded) | 5/5 | 3/5 | tb1, tb2 | 81.18 | 0.589 / 0.295 | 1.78 / 1.87 / 0.57 | tb1 unresolved after G140.00, tb2 unresolved after G140.00 |
| prior/intersection 1008832943 / 818420037 | staggered · s01wv4 | QUALIFIED_WINDOW | eligible / eligible (0 robot-pair events recorded) | 5/5 | 5/5 | tb1, tb2 | 0.00 | 0.770 / 0.403 | 2.69 / 2.74 / 0.57 | tb1 G62.53, tb2 G87.56 |
| prior/corridor 1008832944 / 1858874336 | simultaneous · s02sv4 | QUALIFIED_WINDOW | eligible / eligible (0 robot-pair events recorded) | 5/5 | 4/5 | tb1, tb2 | 81.60 | 0.650 / 0.307 | 2.49 / 2.14 / 0.71 | tb1 unresolved after G140.00, tb2 unresolved after G140.00 |
| prior/corridor 1008832944 / 1858874336 | staged · s02yv4 | QUALIFIED_WINDOW | eligible / eligible (0 robot-pair events recorded) | 9/9 | 8/9 | tb1, tb2 | 0.00 | 0.796 / 0.411 | 4.64 / 5.74 / 0.71 | tb1 G82.99, tb2 unresolved after G140.00; earlier exit G48.83 |
| closeout/intersection 1752129123 / 714437029 | simultaneous · x2s | QUALIFIED_WINDOW | eligible / eligible (0 robot-pair events recorded) | 5/5 | 3/5 | tb1, tb2 | 81.14 | 0.575 / 0.279 | 1.80 / 1.89 / 0.58 | tb1 unresolved after G140.00, tb2 unresolved after G140.00 |
| closeout/intersection 1752129123 / 714437029 | staggered · x2wr | UNQUALIFIED_PRESERVED | ineligible / ineligible (0 robot-pair events recorded) | 5/5 | 5/5 | tb1, tb2 | 0.00 | 0.780 / 0.411 | 2.70 / 2.79 / 0.58 | tb1 G62.52, tb2 G87.56 |
| closeout/corridor 825642301 / 1871205707 | staged · n2r | QUALIFIED_WINDOW | eligible / eligible (0 robot-pair events recorded) | 9/9 | 8/9 | tb1, tb2 | 40.96 | 0.622 / 0.241 | 4.24 / 5.53 / 0.70 | tb1 unresolved after G140.00, tb2 unresolved after G140.00; earlier exit G43.87 |
| closeout/corridor 825642301 / 1871205707 | simultaneous · n2s | UNQUALIFIED_PRESERVED | ineligible / ineligible (0 robot-pair events recorded) | 5/5 | 4/5 | tb1, tb2 | 81.62 | 0.741 / 0.395 | 2.47 / 2.06 / 0.71 | tb1 unresolved after G140.00, tb2 unresolved after G140.00 |
| closeout/intersection 1623856041 / 400740481 | staggered · x3w | UNQUALIFIED_PRESERVED | ineligible / ineligible (0 robot-pair events recorded) | 5/5 | 5/5 | tb1, tb2 | 0.00 | 0.765 / 0.396 | 2.70 / 2.79 / 0.55 | tb1 G62.56, tb2 G87.51 |
| closeout/intersection 1623856041 / 400740481 | simultaneous · x3s | UNQUALIFIED_PRESERVED | ineligible / ineligible (0 robot-pair events recorded) | 5/5 | 3/5 | tb1, tb2 | 81.14 | 0.589 / 0.291 | 1.81 / 1.87 / 0.55 | tb1 unresolved after G140.00, tb2 unresolved after G140.00 |
| closeout/corridor 1392729017 / 1961763301 | simultaneous · n3sr | UNQUALIFIED_PRESERVED | ineligible / ineligible (0 robot-pair events recorded) | 5/5 | 4/5 | tb1, tb2 | 81.63 | 0.718 / 0.372 | 2.48 / 2.09 / 0.73 | tb1 unresolved after G140.00, tb2 unresolved after G140.00 |
| closeout/corridor 1392729017 / 1961763301 | staged · n3r | UNQUALIFIED_PRESERVED | ineligible / ineligible (0 robot-pair events recorded) | 9/9 | 8/9 | tb1, tb2 | 0.00 | 0.830 / 0.420 | 4.70 / 6.31 / 0.72 | tb1 G83.01, tb2 G136.54 |

## Attempt ledger

| Physical attempt | Selected for | Run / closure | Ordered goal outcomes | Witness |
| --- | --- | --- | --- | --- |
| x2s | x2s | started_with_unmet_fixed_goals / QUALIFIED_WINDOW | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb1@55 canceled, tb2@55 canceled | [summary](../../../local-runs/e02close/analysis-x2s/summary.json) |
| n2r | n2r | started_with_unmet_fixed_goals / QUALIFIED_WINDOW | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb2@40 succeeded, tb1@55 succeeded, tb1@75 succeeded, tb2@95 succeeded, tb2@110 succeeded, tb2@125 canceled | [summary](../../../local-runs/e02close/analysis-n2r/summary.json) |
| x2w | — | start_failure / UNQUALIFIED_PRESERVED | tb1@25 start_failure, tb2@25 start_failure, tb3@25 start_failure, tb1@55 start_failure, tb2@80 start_failure | [summary](../../../local-runs/e02close/analysis-x2w/summary.json) |
| x2wr | x2w | all_fixed_goals_succeeded / UNQUALIFIED_PRESERVED | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb1@55 succeeded, tb2@80 succeeded | [summary](../../../local-runs/e02close/analysis-x2wr/summary.json) |
| n2s | n2s | started_with_unmet_fixed_goals / UNQUALIFIED_PRESERVED | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb1@55 succeeded, tb2@55 aborted | [summary](../../../local-runs/e02close/analysis-n2s/summary.json) |
| x3w | x3w | all_fixed_goals_succeeded / UNQUALIFIED_PRESERVED | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb1@55 succeeded, tb2@80 succeeded | [summary](../../../local-runs/e02close/analysis-x3w/summary.json) |
| n3s | — | start_failure / UNQUALIFIED_PRESERVED | tb1@25 start_failure, tb2@25 start_failure, tb3@25 start_failure, tb1@55 start_failure, tb2@55 start_failure | [summary](../../../local-runs/e02close/analysis-n3s/summary.json) |
| x3s | x3s | started_with_unmet_fixed_goals / UNQUALIFIED_PRESERVED | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb1@55 aborted, tb2@55 aborted | [summary](../../../local-runs/e02close/analysis-x3s/summary.json) |
| n3r | n3r | started_with_unmet_fixed_goals / UNQUALIFIED_PRESERVED | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb2@40 succeeded, tb1@55 succeeded, tb1@75 succeeded, tb2@95 succeeded, tb2@110 succeeded, tb2@125 canceled | [summary](../../../local-runs/e02close/analysis-n3r/summary.json) |
| n3sr | n3s | started_with_unmet_fixed_goals / UNQUALIFIED_PRESERVED | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb1@55 succeeded, tb2@55 aborted | [summary](../../../local-runs/e02close/analysis-n3sr/summary.json) |
| s01sv4r01 | s01sv4r01 | started_with_unmet_fixed_goals / QUALIFIED_WINDOW | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb1@55 canceled, tb2@55 canceled | [summary](../../../local-runs/e02v4/analysis-s01sv4r01/summary.json) |
| s01wv4 | s01wv4 | all_fixed_goals_succeeded / QUALIFIED_WINDOW | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb1@55 succeeded, tb2@80 succeeded | [summary](../../../local-runs/e02v4/analysis-s01wv4/summary.json) |
| s02sv4 | s02sv4 | started_with_unmet_fixed_goals / QUALIFIED_WINDOW | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb1@55 succeeded, tb2@55 aborted | [summary](../../../local-runs/e02v4/analysis-s02sv4/summary.json) |
| s02yv4 | s02yv4 | started_with_unmet_fixed_goals / QUALIFIED_WINDOW | tb1@25 succeeded, tb2@25 succeeded, tb3@25 succeeded, tb2@40 succeeded, tb1@55 succeeded, tb1@75 succeeded, tb2@95 succeeded, tb2@110 succeeded, tb2@125 canceled | [summary](../../../local-runs/e02v4/analysis-s02yv4/summary.json) |
| s01sv4 | — | start_failure / UNQUALIFIED_PRESERVED | tb1@25 start_failure, tb2@25 start_failure, tb3@25 start_failure, tb1@55 start_failure, tb2@55 start_failure | [summary](../../../local-runs/e02v4/analysis-s01sv4/summary.json) |

The [JSON report](summary.json) includes contact scope and observed counts, goal UUIDs, requested endpoints, occupancy intervals, censored exits, and per-pair proximity.
