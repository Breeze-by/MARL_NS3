"""Summarize preregistered EXP-02 pairs from existing analyze.py summaries.

Example:
    python3 -B tools/exp02/closeout_summary.py \
        --plan local-runs/e02close/paired-plan.json --prior-dir local-runs/e02v4 \
        --out-dir local-runs/e02close/pair-report

Default analysis input is BATCH/analysis-CASE/summary.json. An optional
``--evidence-map`` JSON object accepts ``use`` (planned case -> selected rerun
case), ``summaries`` (case -> explicit summary file), and ``attempts`` (extra
case -> batch directory). Relative map paths resolve beside the map file.
The plan's prior_pair explicitly selects the historical cases. Extra or
superseded attempts stay in the evidence ledger. A summary may be absent.
The script reads records and writes report artifacts only.
"""

import argparse
from collections import Counter, defaultdict
import json
import os
from pathlib import Path


SEED_KEYS = ('physics_seed', 'network_seed', 'native_rng_run')
SCOPES = ('monitored', 'native')
ROBOTS = ('tb1', 'tb2', 'tb3')
TERMINAL_STATES = {'QUALIFIED_WINDOW', 'STOPPED_WITH_CLOSURE', 'UNQUALIFIED_PRESERVED'}


def load(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def latest_states(batch):
    journal = batch / 'execution.jsonl'
    states = {}
    if journal.is_file():
        # The live sequential runner may be appending its next line.
        for line in journal.read_text().splitlines(keepends=True):
            if line.endswith('\n') and line.strip():
                row = json.loads(line)
                states[row['slot']] = row
    return states


def case_metadata(batch, case):
    ready = load(batch / 'ready' / f'{case}.json')
    if not ready:
        ready = load(batch / 'prepared' / f'{case}.json').get('ready', {})
    order = load(batch / 'workorders' / f'{case}.json')
    condition = ready.get('network', {}).get('ros_delay', {}).get('condition')
    seeds = ready.get('fixed_seeds', {})
    window = order.get('window_g') or [order.get('start_g'), order.get('end_g')]
    return dict(scenario=order.get('scenario_id'), seeds=tuple(seeds.get(k) for k in SEED_KEYS),
                session=ready.get('network', {}).get('session_id'), transport=condition,
                world_sha256=ready.get('world_sha256'), starts=ready.get('common_start_xy_yaw'),
                window_g=window, resources={r['id']: r['bounds'] for r in order.get('resources', [])},
                workorder=order)


def design_checks(expected, actual, *, rerun):
    keys = ('scenario', 'seeds', 'transport', 'world_sha256', 'starts', 'window_g', 'resources')
    checks = {key: expected[key] == actual[key] for key in keys}
    checks['session'] = (actual['session'] is not None if rerun else expected['session'] == actual['session'])
    checks['workorder'] = bool(expected['workorder']) and all(
        expected['workorder'].get(key) == actual['workorder'].get(key)
        for key in ('goals', 'resources', 'mode', 'injections'))
    complete = all(actual[key] for key in ('scenario', 'transport', 'world_sha256', 'starts', 'workorder'))
    checks['metadata_present'] = complete and all(v is not None for v in (*actual['seeds'], *actual['window_g']))
    return checks


def last_exit(occupancy, coverage):
    intervals = occupancy['intervals_g']
    isolated = occupancy['isolated_samples_g']
    last = coverage.get('last_g')
    gap_starts = {gap[0] for gap in coverage.get('missing_intervals_g', [])}
    exits = [hi for _, hi in intervals if last is not None and hi < last and hi not in gap_starts]
    latest = max([hi for _, hi in intervals] + isolated, default=None)
    if latest is None:
        state = 'no_entry_observed'
    elif latest in exits:
        state = 'exit_observed'
    else:
        state = 'exit_unresolved_after_last_occupancy'
    return dict(state=state, last_exit_g=max(exits, default=None), last_occupied_g=latest)


def compact_resources(summary):
    resources = {}
    for name, row in summary.get('resource_evidence', {}).items():
        nominal = row['nominal_participants']
        occupants = row['observed_occupants']
        entries = row['base_in_region']
        required = '/'.join(sorted(nominal)) if len(nominal) == 2 else None
        overlaps = row['simultaneous_base_in_region']
        resources[name] = dict(
            bounds=row['bounds'], nominal_participants=nominal, observed_occupants=occupants,
            nominal_participant_exposure=(set(nominal) <= set(occupants) if nominal and entries else None),
            focus_pair=required, focus_overlap_sim_s=overlaps.get(required, {}).get('duration_sim_s'),
            occupancy={r: dict(e, **last_exit(e, summary['robot_motion'][r]['model_coverage']))
                       for r, e in entries.items()}, pair_overlap=overlaps)
    return resources


def read_attempt(batch, case, states, summary_path):
    summary = load(summary_path)
    meta = case_metadata(batch, case)
    journal = states.get(case)
    if summary and (summary['schema'] != 'exp02-analysis-v1' or summary['case_id'] != case
                    or (meta['scenario'] is not None and summary['scenario_id'] != meta['scenario']
                        or meta['workorder'] and summary['window_g'] != meta['window_g'])):
        raise ValueError(f'Summary identity or window mismatch for {case}: {summary_path}')
    closure = summary.get('runner_closure') or journal
    terminal = bool(closure and closure['state'] in TERMINAL_STATES)
    qualified = summary.get('qualification', {})
    scopes = {scope: qualified.get(f'eligible_for_{scope}_stream_comparison') for scope in SCOPES}
    goals = summary.get('task_goals', [])
    expected_goals = meta['workorder'].get('goals', [])
    outcomes = dict(Counter(goal['outcome'] for goal in goals))
    fields = ('goal_id', 'robot', 'release_g', 'accepted_g', 'terminal_g', 'outcome', 'target',
              'requested_merge_map_target', 'region_endpoint_resolution', 'uuid')
    native = summary.get('native_contact', {})
    ros = summary.get('contact', {})
    motion = ['measured_path_length_m', 'first_last_displacement_m', 'max_displacement_from_first_m']
    return dict(case=case, batch=str(batch), summary_path=str(summary_path) if summary else None,
                chosen_for=[], metadata={k: v for k, v in meta.items() if k != 'workorder'},
                runner_closure=closure, runner_terminal=terminal,
                original_post_exit_qualified=qualified.get('original_post_exit_qualified'),
                autonomy_started=qualified.get('autonomy_started'),
                status=summary.get('status') or ('closure_without_summary' if terminal else
                                                'awaiting_closure' if closure else 'no_attempt_record'),
                eligible=scopes, model_window_covered=qualified.get('paired_model_coverage'),
                contact=dict(monitored_coverage=qualified.get('monitored_contact_coverage'),
                             monitored_episode_counts=ros.get('model_event_counts'),
                             native_whole_window=native.get('whole_stream_window_coverage'),
                             native_calibrated=native.get('calibration_for_stream'),
                             native_stamp_trace_complete=native.get('stamp_trace', {}).get('complete'),
                             native_episode_counts=native.get('model_event_counts')),
                goals=dict(scheduled=len(expected_goals) if meta['workorder'] else None,
                           accepted=sum(g.get('accepted_g') is not None for g in goals) if summary else None,
                           succeeded=outcomes.get('succeeded', 0) if summary else None,
                           all_succeeded=(len(expected_goals) == outcomes.get('succeeded', 0)
                                          and len(goals) == len(expected_goals))
                           if summary and expected_goals else None, outcomes=outcomes,
                           rows=[{k: g.get(k) for k in fields} for g in goals]),
                resources=compact_resources(summary),
                pair_proximity={p: {k: row.get(k) for k in ('minimum_center_distance_m',
                                'minimum_center_distance_g', 'minimum_base_clearance_m',
                                'minimum_base_clearance_g')} for p, row in summary.get('pair_proximity', {}).items()},
                motion={robot: {k: entry.get(k) for k in motion}
                        for robot, entry in summary.get('robot_motion', {}).items()})


def summarize(plan_path, prior_dir, evidence_path):
    plan = load(plan_path)
    if plan['transport'] != 'A0':
        raise ValueError('EXP-02 closeout plan must use ROS-direct A0')
    batch = plan_path.parent
    mapping = load(evidence_path) if evidence_path is not None else {}
    if evidence_path is not None and not evidence_path.is_file():
        raise FileNotFoundError(evidence_path)
    if mapping.keys() - {'use', 'summaries', 'attempts'}:
        raise ValueError('Evidence mapping accepts only use, summaries and attempts')
    base = evidence_path.parent if evidence_path is not None else batch
    use, summaries = mapping.get('use', {}), mapping.get('summaries', {})
    attempt_dirs = {case: (base / path).resolve() for case, path in mapping.get('attempts', {}).items()}
    states = {d: latest_states(d) for d in {batch, prior_dir, *attempt_dirs.values()}}
    groups = defaultdict(list)
    originals = {}
    sources = {}

    for family, cases in plan['prior_pair'].items():
        for case in cases:
            expected = case_metadata(prior_dir, case)
            scenario = expected['scenario']
            if not scenario or scenario in sources:
                raise ValueError(f'Cannot match historical case scenario for {case}')
            sources[scenario] = family
            groups['prior', family, expected['seeds']].append((case, expected))
            originals[case] = prior_dir

    for row in plan['plan']:
        case, source = row['case'], row['source']
        expected = case_metadata(prior_dir, source)
        family = sources[expected['scenario']]
        seed = (row['physics_seed'], row['native_seed'], expected['seeds'][2])
        groups['closeout', family, seed].append((case, dict(expected, seeds=seed, session=row['session'])))
        if case in originals:
            raise ValueError(f'Duplicate planned case {case}')
        originals[case] = batch
        originals[source] = prior_dir

    slots = {case: originals[case] for rows in groups.values() for case, _ in rows}
    if not use.keys() <= slots.keys():
        raise ValueError('use keys must be registered comparison cases')
    if any(case in originals and d != originals[case] for case, d in attempt_dirs.items()):
        raise ValueError('attempts cannot relocate a registered case or source')
    for case, chosen in use.items():
        if chosen != case and chosen in slots:
            raise ValueError(f'{chosen} is already a registered slot')
        if chosen not in attempt_dirs:
            attempt_dirs[chosen] = slots[case]
    dirs = {**{case: batch for case in states[batch]}, **attempt_dirs, **originals}
    if not summaries.keys() <= dirs.keys():
        raise ValueError('Declare the batch of extra summary cases using attempts')
    attempts = {}
    for case, d in dirs.items():
        summary_path = base / summaries[case] if case in summaries else d / f'analysis-{case}' / 'summary.json'
        if case in summaries and not summary_path.is_file():
            raise FileNotFoundError(summary_path)
        attempts[case] = read_attempt(d, case, states[d], summary_path.resolve())

    pairs = []
    for (cohort, family, seed), registered in groups.items():
        if len(registered) != 2:
            raise ValueError(f'{cohort}/{family}/{seed} requires two registered arms')
        pair_id = f'{cohort}-{family}-{seed[0]}-{seed[1]}-{seed[2]}'
        members = []
        for case, expected in registered:
            chosen = use.get(case, case)
            if attempts[chosen]['chosen_for']:
                raise ValueError(f'Attempt {chosen} cannot stand for two slots')
            actual = case_metadata(dirs[chosen], chosen)
            checks = design_checks(expected, actual, rerun=chosen != case)
            arm = expected['scenario'].rsplit('-', 1)[-1]
            members.append(dict(planned_case=case, selected_case=chosen, arm=arm, design_checks=checks))
            attempts[chosen]['chosen_for'].append(case)
        first, second = [expected for _, expected in registered]
        design = {k: first[k] == second[k] for k in ('world_sha256', 'starts', 'transport', 'window_g', 'resources')}
        if members[0]['arm'] == members[1]['arm']:
            raise ValueError(f'{pair_id} has duplicate arms')
        matched = all(design.values()) and all(all(row['design_checks'].values()) for row in members)
        eligibility = {s: matched and all(attempts[row['selected_case']]['eligible'][s] is True for row in members)
                       for s in SCOPES}
        pairs.append(dict(id=pair_id, cohort=cohort, family=family, seeds=dict(zip(SEED_KEYS, seed)),
                          design_checks=design, matched=matched, eligible=eligibility, members=members))

    counts = {}
    for key in dict.fromkeys((pair['cohort'], pair['family']) for pair in pairs):
        group = [pair for pair in pairs if (pair['cohort'], pair['family']) == key]
        members = [m for pair in group for m in pair['members']]
        report_scopes = {}
        for scope in SCOPES:
            eligible = [attempts[m['selected_case']] for m in members
                        if all(m['design_checks'].values()) and attempts[m['selected_case']]['eligible'][scope] is True]
            report_scopes[scope] = dict(eligible_cases=len(eligible),
                all_goals_succeeded=sum(case['goals']['all_succeeded'] is True for case in eligible),
                nominal_participants_exposed=sum(any(r['nominal_participant_exposure'] is True
                                                     for r in case['resources'].values()) for case in eligible),
                eligible_pairs=sum(pair['eligible'][scope] for pair in group))
        counts['/'.join(key)] = dict(planned_pairs=len(group), planned_cases=len(members), **report_scopes)

    return dict(schema='exp02-closeout-summary-v1', plan=str(plan_path), prior_dir=str(prior_dir),
                evidence_map=str(evidence_path) if evidence_path is not None else None,
                closeout_sequence=[row['case'] for row in plan['plan']],
                counts=counts, pairs=pairs, attempts=attempts)


def fmt(value, places=2):
    return '—' if value is None else f'{value:.{places}f}'


def scope_status(value):
    return '—' if value is None else 'eligible' if value else 'ineligible'


def fraction(top, bottom):
    return '—' if top is None or not bottom else f'{top}/{bottom}'


def focus_resource(case):
    resources = case['resources']
    return next(iter(resources.values())) if len(resources) == 1 else {}


def format_exits(resource):
    reports = []
    for robot in resource.get('observed_occupants', []):
        row = resource['occupancy'][robot]
        exit_g = row['last_exit_g']
        if row['state'] == 'exit_observed':
            reports.append(f'{robot} G{fmt(exit_g)}')
        else:
            earlier = f'; earlier exit G{fmt(exit_g)}' if exit_g is not None else ''
            reports.append(f"{robot} unresolved after G{fmt(row['last_occupied_g'])}{earlier}")
    return ', '.join(reports) or '—'


def markdown(report, out_dir, has_chart):
    lines = ['# EXP-02 paired closeout', '',
             'Prior and closeout seeds are shown separately. Case qualification, verified action outcomes, '
             'and observed resource exposure use separate counts. Native-contact eligibility bounds '
             'negative claims about the recorded physics stream. Partial streams can still show positive events.', '',
             '| Cohort / scenario | Scope | Eligible cases / planned | All goals succeeded / eligible | '
             'Nominal users observed / eligible | Eligible pairs / planned |',
             '| --- | --- | ---: | ---: | ---: | ---: |']
    for key, row in report['counts'].items():
        for scope in SCOPES:
            data = row[scope]
            n = data['eligible_cases']
            lines.append(f"| {key} | {scope} | {n}/{row['planned_cases']} | "
                         f"{fraction(data['all_goals_succeeded'], n)} | "
                         f"{fraction(data['nominal_participants_exposed'], n)} | "
                         f"{data['eligible_pairs']}/{row['planned_pairs']} |")
    if has_chart:
        lines += ['', '![Observed resource overlap and minimum oriented chassis clearance by pair](comparison.png)']
    lines += ['', '## Same-seed comparisons', '',
              'Resource overlap is simultaneous footprint occupancy of the declared region. The chassis gap '
              'uses the oriented base footprint. An unresolved exit means the last observed occupancy '
              'has no subsequent exit witness. Goal schedules can differ across arms.', '',
              '| Pair and seed (physics / network) | Arm and selected case | Closure | ROS / native scope | '
              'Accepted / scheduled | Succeeded / scheduled | Observed occupants | Focus-pair overlap (s) | '
              'Min center / base gap (m) | Measured path tb1 / tb2 / tb3 (m) | Last exit G |',
              '| --- | --- | --- | --- | ---: | ---: | --- | ---: | ---: | ---: | --- |']
    for pair in report['pairs']:
        for member in pair['members']:
            case = report['attempts'][member['selected_case']]
            resource = focus_resource(case)
            gap = case['pair_proximity'].get(resource.get('focus_pair'), {})
            contact = ' / '.join(scope_status(case['eligible'][s]) for s in SCOPES)
            native_counts = case['contact']['native_episode_counts']
            if native_counts is not None:
                contact += f' ({native_counts.get("robot_robot", 0)} robot-pair events recorded)'
            goals = case['goals']
            closure = (case['runner_closure'] or {}).get('state', case['status'])
            if not all(member['design_checks'].values()):
                closure += ' (design unverified)'
            path = ' / '.join(fmt(case['motion'].get(r, {}).get('measured_path_length_m')) for r in ROBOTS)
            occupants = ', '.join(resource.get('observed_occupants', []))
            if not occupants:
                occupants = 'none observed' if resource.get('occupancy') else '—'
            seeds = pair['seeds']
            lines.append(f"| {pair['cohort']}/{pair['family']} {seeds['physics_seed']} / {seeds['network_seed']} | "
                         f"{member['arm']} · {case['case']} | {closure} | {contact} | "
                         f"{fraction(goals['accepted'], goals['scheduled'])} | "
                         f"{fraction(goals['succeeded'], goals['scheduled'])} | {occupants} | "
                         f"{fmt(resource.get('focus_overlap_sim_s'))} | "
                         f"{fmt(gap.get('minimum_center_distance_m'), 3)} / "
                         f"{fmt(gap.get('minimum_base_clearance_m'), 3)} | {path} | {format_exits(resource)} |")
    lines += ['', '## Attempt ledger', '',
              '| Physical attempt | Selected for | Run / closure | Ordered goal outcomes | Witness |',
              '| --- | --- | --- | --- | --- |']
    for identifier, case in report['attempts'].items():
        source = case['summary_path']
        source = f'[summary]({os.path.relpath(source, out_dir)})' if source else '—'
        outcomes = ', '.join(f"{row['robot']}@{row['release_g']} {row['outcome']}" for row in case['goals']['rows'])
        if not outcomes:
            outcomes = '—'
        closure = (case['runner_closure'] or {}).get('state', '—')
        lines.append(f"| {identifier} | {', '.join(case['chosen_for']) or '—'} | {case['status']} / {closure} | "
                     f"{outcomes} | {source} |")
    lines += ['', 'The [JSON report](summary.json) includes contact scope and observed counts, '
              'goal UUIDs, requested endpoints, occupancy intervals, censored exits, and per-pair proximity.', '']
    return '\n'.join(lines)


def chart(report, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    items = [(pair, member, report['attempts'][member['selected_case']]) for pair in report['pairs']
             for member in sorted(pair['members'], key=lambda m: m['arm'] != 'simultaneous')]
    fig, axes = plt.subplots(1, 2, sharey=True, figsize=(10, max(3.2, 0.31*len(items)+1.55)),
                            layout='constrained')
    for y, (_, member, case) in enumerate(items):
        resource = focus_resource(case)
        gap = case['pair_proximity'].get(resource.get('focus_pair'), {})
        color = '#a34830' if member['arm'] == 'simultaneous' else '#216885'
        for ax, value in zip(axes, (resource.get('focus_overlap_sim_s'), gap.get('minimum_base_clearance_m'))):
            if value is None:
                ax.text(.03, y, '—', transform=ax.get_yaxis_transform(), color='#6b7280', va='center')
                continue
            ax.barh(y, value, height=.56, color=color, alpha=.7)
            ax.plot(value, y, 'o', ms=4, color=color)
    labels = [f"{pair['cohort']} · {case['case']} · {member['arm']}" for pair, member, case in items]
    axes[0].set_yticks(range(len(items)), labels)
    axes[0].set_ylim(len(items)-.5, -.5)
    titles = ['Simultaneous footprint occupancy (s)', 'Minimum oriented base gap (m)']
    for ax, title in zip(axes, titles):
        ax.set_xlabel(title)
        ax.grid(axis='x', alpha=.22)
        ax.axvline(0, color='#59616a', linewidth=.75)
    fig.suptitle('EXP-02 · resource participants in each selected arm', fontweight='semibold')
    fig.savefig(path, dpi=155)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True)
    parser.add_argument('--prior-dir', type=Path, required=True)
    parser.add_argument('--out-dir', type=Path, required=True)
    parser.add_argument('--evidence-map', type=Path)
    parser.add_argument('--no-chart', action='store_true')
    args = parser.parse_args()
    report = summarize(args.plan.resolve(), args.prior_dir.resolve(),
                       args.evidence_map.resolve() if args.evidence_map is not None else None)
    output = args.out_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if not args.no_chart:
        chart(report, output / 'comparison.png')
    (output / 'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    (output / 'report.md').write_text(markdown(report, output, not args.no_chart))
    print(output / 'report.md')


if __name__ == '__main__':
    main()
