# Current MARL_NS3 engineering context

Read README.md, PROJECT.md and docs/CURRENT_STATUS.md before work. This is the current trained-PPO/Gazebo/ROS 2/ns-3 project, not the earlier BASE-only stage.

Keep v1.1.0 weights, observation/Frontier/action/goal semantics and existing SLAM/Nav2 behavior fixed for communication comparisons. RL assigns high-level goals, never velocities. Business traffic must actually traverse ns-3 where specified; no truth or ideal-DDS fallback. Do not automatically start training, robot experiments or NET-02.

The released ROS-direct reference is A0 Navigation V4 from [v2.0.0](docs/releases/ns3-integration-v2.0.0.md). The local q418 four-transport V4 worktree ran 16 qualified 120-sim-second windows (13 central T95 hits). It implements actual delivery of per-robot shared navigation maps and Nav2 paths. Use the [results index](results/README.md) for the released reference, local study and separately scoped navigation diagnostics. Freeze equivalent navigation behavior and actual business inputs in each future comparison. No automatic further experiment.

Historical B-path, Wi-Fi and delay cohorts used distinct contracts. Keep their original failure and missing-data records and consult the [archive index](archive/README.md) for their scope.

Use `docs/` for Markdown guidance, `results/` for compact summaries and `local-runs/` for raw runs. Keep source bindings, old-numbered native paths and Git common stores documented in [LOCAL_ENVIRONMENT](docs/LOCAL_ENVIRONMENT.md). Create new run directories under `local-runs/`.

Use current results/docs rather than resurrecting outdated no-RL/no-network statements. Preserve failures and exact model provenance. Follow the user's present authorization; normal commits must exclude raw runs/caches. Use RTK for supported commands on this workstation.

User direction (2026-11-13): Use T95 (first quality-valid 95% coverage) as the completion metric for subsequent work; do not newly calculate/report T98 or AUC. Reaching T95 counts as task coverage completion, not proof of natural policy termination. Preserve unreached, missing and failed runs; keep historical reports/data unchanged. This round did not change the frozen controller's stopping logic. Independent evaluation must not feed truth back into policy inputs; subsequent T95 experiment termination uses the existing legitimate stop chain. The root session reviews and supervises; implementation and checks are delegated to execution subagents unless the user changes this preference.
