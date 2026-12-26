# Current MARL_NS3 engineering context

Read README.md, PROJECT.md and docs/CURRENT_STATUS.md before work.

**User direction, 2026-12-26.** For new single-AP communication experiments in Gazebo, use [Light v1.0.0](docs/releases/stage-v3-light-v1.0.0.md) via [`/usr/bin/python3 -B -m tools.tb_light`](tools/tb_light/README.md). Specify `--arm good` or `--arm load:240`. New plans default to `light`. Select `--profile compact` only for an explicit comparison. Run and archive using the order's sealed profile. Both profiles use the last received observations, lossless grid compression and the fixed 5-simulation-second allocation period. Preserve existing D0, guarded and hold-study orders for reproduction. Dual-AP studies keep their separate entry. This simulation decision does not authorize training or real-robot deployment. [Evidence and limits](results/tb-light/README.md)

**Wi-Fi revision, 2026-12-23.** New wireless orders use R92 interval admission, per-connection FIFO and a three-simulation-second preflight. Preserve the two-second worker and original records for tbw22, tbsync22 and tbwi23. See [version bindings and study design](tools/tb_wifi/README.md).

**Waffle v3 Wi-Fi study, 2026-12-22.** [`tools.tb_wifi`](tools/tb_wifi/README.md) ran native ns-3.40 business traffic under `good`, `poor` and `weak`. D0 remains the release default. New runs require separate authorization and the existing navigation and safety constraints. Keep [these results](results/tb-wifi/README.md) separate from the [manual communication interventions](results/tb-comm-stable/README.md).

**User direction, 2026-12-21.** Specify all future communication delays and jitter in simulation seconds. Use the simulation clock to decide when to release messages. Keep earlier host-millisecond trials as historical evidence only. For separately authorized new Waffle fixed-delay, jitter and application-frame loss orders, prefer [`python3 -B -m tools.tb_stable`](tools/tb_stable/README.md). Explicit reproductions retain the original entry and protocol, including `tools.tb_comm` for the original three-stage study. The MR3 gateway uses the R92 simulation clock. Keep the physics clock and independent safety stops outside the communication impairment.

**Waffle v3 safety revision v2.3.0** (`MR3-STAGE-V3-SAFE-v2.3.0`) freezes `waffle-f1-a2-c0-safe-v2.3` with isolated D0 business transport. The default allocation period is 5 simulation seconds. The 2-second option requires explicit selection at plan time. Keep the period fixed within transport comparisons. [Release and acceptance](docs/releases/stage-v3-safe-v2.3.0.md) · [Cadence evidence](results/tb-cadence/README.md)

**Waffle navigation v3.0.0** (`MR3-NAVIGATION-STAGE-v3.0.0`) fixes F1 + A2 + C0. For D0 navigation baseline simulations use [the managed entry](tools/tb_t98/README.md) `python3 -B -m tools.tb_t98` for both plan and run with case IDs ending in `f1a2`. It delegates to the unchanged release runner `tools.tb_t98.baseline` and archives eligible outputs only after the final audit. Pre-existing orders without a storage policy keep their original entry. Restore cold files before historical reanalysis as described in [archive/README.md](archive/README.md). Keep C1 and C2 paused. F0 + A0 + C0 is a historical fallback only. The release runner checks that dispatch has stopped before retiring a future allocation wait on T98. Preserve clock, motion and closure protections. [Release scope](docs/releases/navigation-stage-v3.0.0.md)

Freeze navigation, Frontier, joint masking, goal lifecycle, SLAM/Nav2, physics and safety settings within each transport comparison. The central selector assigns high-level goals and Nav2 controls motion. Business traffic must actually traverse ns-3 where specified. No runtime policy fallback, truth input or ideal-DDS bypass. Do not automatically start experiments, training or NET-02.

## Historical protocols

Reproduce Stage V2 comparisons with their original `base26-v2` and `room-observed-gain-rate-v1` configuration. The trained PPO v1.1.0 comparator retains fixed weights, the 701-dimensional encoding and deterministic CPU inference. Do not transfer previous communication results to v3. [Earlier exploration plan](NEXT_STAGE_EXPLORATION_PLAN.md)

The Stage V2 communication package covers A0, D0, D500 and B in `Rooms6101-Wide-v1`. The pilot completed four qualified windows and retained one separate A0 pre-autonomy startup failure. The matched study reached central T95 in all 20 simple-rule and all 20 fixed-PPO windows and records per-robot travel distances. Apply the comparison within this map and its five matched seeds. The release tag is `MR3-STAGE-V2-COMMUNICATION-v1.0.0`. Preserve the archived run paths and follow the release note to the runtime handoff. [Release notes](docs/releases/stage-v2-communication-v1.0.0.md) · [Matched results](results/navigation-stage-v2-communication/README.md)

The original `MR3-NAVIGATION-STAGE-v2.0.0` freeze validated ROS-direct A0 across three maps. `Rooms6101-Wide-v1` is the primary map, `Zigzag-Baffle-Wide-v1` is secondary, and pillar gallery is supplemental. [Navigation release](docs/releases/navigation-stage-v2.0.0.md) · [Freeze report](results/navigation-stage-v2/navigation-freeze-test-report.md)

The earlier [NS-3 integration release](docs/releases/ns3-integration-v2.0.0.md) is the historical A0 Navigation V4 reference. The local q418 worktree implements four transport paths with actual delivery of per-robot shared navigation maps and Nav2 paths. The [Rooms and pillar-gallery replication](results/rooms-pillar-communication/README.md) completed 64 qualified windows, 52 central T95 hits, and matched odometry provenance. The measured B path did not show a consistent slowdown versus D0 across eight seed pairs per map. Keep these results separate from q418, earlier delay doses and navigation diagnostics. Use equivalent navigation behavior and actual business inputs in each future comparison. No automatic further experiment.

Historical B-path, Wi-Fi and delay cohorts used distinct contracts. Keep their original failure and missing-data records and consult the [archive index](archive/README.md) for their scope.

## Working rules

Use `docs/` for Markdown guidance, `results/` for compact summaries and `local-runs/` for raw runs. Keep source bindings, old-numbered native paths and Git common stores documented in [LOCAL_ENVIRONMENT](docs/LOCAL_ENVIRONMENT.md). Create new run directories under `local-runs/`.

Use current results/docs rather than resurrecting outdated no-RL/no-network statements. Preserve failures and exact model provenance. Follow the user's present authorization; normal commits must exclude raw runs/caches. Use RTK for supported commands on this workstation.

The user's 2026-12-17 direction supersedes the earlier coverage rules for new Waffle exploration. Record only T95 and T98 as coverage metrics, using the first quality-valid central receipt at each threshold, relative to G20. T95 is a milestone. The first T98 triggers the existing orderly stop chain. Otherwise end exploration at G140 (120 simulation seconds), subject to all earlier safety stops. Do not require a full 23 decisions after early completion. Omit T90, final coverage and AUC. Keep unreached thresholds, missing data, protection events and failed runs distinct. Preserve the sealed decision period, physics, action closure and safety checks. The evaluator consumes the exact central captures and keeps reference truth out of policy inputs. Preserve historical data, reports and original protocols for explicit reproductions and fixed-duration passage tasks.

The root session reviews and supervises. Implementation and checks are delegated to execution subagents unless the user changes this preference.
