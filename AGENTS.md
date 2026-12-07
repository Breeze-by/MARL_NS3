# Current MARL_NS3 engineering context

Read README.md, PROJECT.md and docs/CURRENT_STATUS.md before work. The current Gazebo/ROS 2/ns-3 project uses an approved deterministic navigation baseline and retains the trained PPO for research.

Use `base26-v2` with deterministic `room-observed-gain-rate-v1` for future communication comparisons. Freeze the selector, Frontier, joint masking, goal lifecycle, SLAM/Nav2 and safety settings within each comparison. PPO v1.1.0 and its 701-dimensional encoding are retained as a fallback research comparator, with no runtime fallback. The central selector assigns high-level goals and Nav2 controls motion. Business traffic must actually traverse ns-3 where specified. No truth or ideal-DDS fallback. Do not automatically start training, robot experiments or NET-02.

The approved navigation release scope is ROS-direct A0 only. Four-arm wiring is outside the release scope. Use `Rooms6101-Wide-v1` as the primary map, `Zigzag-Baffle-Wide-v1` as secondary, and pillar gallery as supplemental. The release tag is `MR3-NAVIGATION-STAGE-v2.0.0`. [Release notes](docs/releases/navigation-stage-v2.0.0.md) · [Freeze report](results/navigation-stage-v2/navigation-freeze-test-report.md)

The earlier [NS-3 integration release](docs/releases/ns3-integration-v2.0.0.md) is the historical A0 Navigation V4 reference. The local q418 worktree implements four transport paths with actual delivery of per-robot shared navigation maps and Nav2 paths. The [Rooms and pillar-gallery replication](results/rooms-pillar-communication/README.md) completed 64 qualified windows, 52 central T95 hits, and matched odometry provenance. The measured B path did not show a consistent slowdown versus D0 across eight seed pairs per map. Keep these results separate from q418, earlier delay doses and navigation diagnostics. Use equivalent navigation behavior and actual business inputs in each future comparison. No automatic further experiment.

Historical B-path, Wi-Fi and delay cohorts used distinct contracts. Keep their original failure and missing-data records and consult the [archive index](archive/README.md) for their scope.

Use `docs/` for Markdown guidance, `results/` for compact summaries and `local-runs/` for raw runs. Keep source bindings, old-numbered native paths and Git common stores documented in [LOCAL_ENVIRONMENT](docs/LOCAL_ENVIRONMENT.md). Create new run directories under `local-runs/`.

Use current results/docs rather than resurrecting outdated no-RL/no-network statements. Preserve failures and exact model provenance. Follow the user's present authorization; normal commits must exclude raw runs/caches. Use RTK for supported commands on this workstation.

User direction (2026-11-13): Use T95 (first quality-valid 95% coverage) as the completion metric for subsequent work; do not newly calculate/report T98 or AUC. Reaching T95 counts as task coverage completion, not proof of natural policy termination. Preserve unreached, missing and failed runs; keep historical reports/data unchanged. This round did not change the frozen controller's stopping logic. Independent evaluation must not feed truth back into policy inputs; subsequent T95 experiment termination uses the existing legitimate stop chain. The root session reviews and supervises; implementation and checks are delegated to execution subagents unless the user changes this preference.
