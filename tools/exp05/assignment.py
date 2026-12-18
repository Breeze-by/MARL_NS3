"""EXP-05 assignment kernels and original sequential C0 admission.

The raw decisions bind to a single observation. Only the returned JointAction
is admitted by slot_mask. Neither representation is a dispatch receipt.
"""
from fractions import Fraction
import math
from time import perf_counter

import numpy as np
import scipy
from scipy.optimize import linear_sum_assignment

from multi_robot_exploration.allocation import JointAction, KEEP, WAIT
from multi_robot_exploration.joint import _base_slot_mask, slot_mask, slot_to_choice


def supercover(a, b):
    """Cells touched by the segment between grid centres, including corner ties."""
    r, c = a
    dr, dc = b[0]-r, b[1]-c
    sr, sc = (1 if dr > 0 else -1), (1 if dc > 0 else -1)
    nr, nc = abs(dr), abs(dc)
    i = j = 0
    yield r, c
    while i < nr or j < nc:
        # Compare the next half-cell crossing times without rounding.
        delta = (2*i+1)*nc - (2*j+1)*nr
        if delta == 0:
            yield r+sr, c
            yield r, c+sc
        if delta <= 0:
            i += 1
            r += sr
        if delta >= 0:
            j += 1
            c += sc
        yield r, c


def _cell(grid, xy):
    ox, oy = grid['origin'][:2]
    res = grid['resolution']
    return math.floor((xy[1]-oy)/res), math.floor((xy[0]-ox)/res)


def _greedy(obs, edges, commitments, radius, beta):
    """Burgard Algorithm 1 with metre costs and the registered KEEP adaptation."""
    grid = obs['map']
    candidates = obs['candidates']
    utility = {idx: 1. for indices in edges.values() for idx in indices}
    evidence = dict(radius_m=radius, beta_per_m=beta, commitments=commitments, rounds=[],
                    rays=0, blocked_rays=0, unknown_cells=0, unknown_rays=0)

    def update(source):
        origin = _cell(grid, source)
        for idx in list(utility):
            target = candidates[idx]['position']
            cell = _cell(grid, target)
            if origin == cell:
                del utility[idx]
                continue
            distance = math.dist(source, target)
            if distance >= radius:
                continue
            evidence['rays'] += 1
            unknown = 0
            for p in supercover(origin, cell):
                value = grid['cells'][p]
                if value == 100:
                    evidence['blocked_rays'] += 1
                    break
                if value < 0:
                    unknown += 1
            else:
                utility[idx] -= 1. - distance/radius
            evidence['unknown_cells'] += unknown
            evidence['unknown_rays'] += int(unknown > 0)

    for source in commitments:
        update(source)
    choices = {}
    while utility:
        scores = [(utility[idx] - beta*candidates[idx]['path_cost_estimate_m'], row, idx)
                  for row, indices in edges.items() for idx in indices if idx in utility]
        score, row, idx = min(scores, key=lambda pair: (-pair[0], pair[1], pair[2]))
        evidence['rounds'].append(dict(row=row, index=idx, utility=utility[idx],
            score=score, scores=[dict(row=i, index=j, score=s) for s,i,j in scores]))
        choices[row] = idx
        for candidate in edges[row]:
            utility.pop(candidate, None)
        update(candidates[idx]['position'])
    return choices, evidence


def _lex_lsap(matrix, real):
    """Refine exact ties only. Earlier rows prefer smaller real columns to WAIT."""
    def solve(start, columns):
        _, cols = linear_sum_assignment(matrix[start:, columns])
        return [columns[k] for k in cols]

    def objective(assignment):
        costs = [float(matrix[row, col]) for row, col in enumerate(assignment) if col < real]
        return -len(costs), sum(map(Fraction.from_float, costs))

    available = list(range(matrix.shape[1]))
    best = solve(0, available)
    for row in range(len(best)):
        for col in available:
            if col >= best[row]:
                break
            if not math.isfinite(matrix[row, col]):
                continue
            tail = solve(row+1, [c for c in available if c != col])
            alternative = best[:row] + [col] + tail
            if objective(alternative) == objective(best):
                best = alternative
                break
        available.remove(best[row])
    return best


def _match(obs, edges, required=None):
    candidates = obs['candidates']
    cells = {idx: _cell(obs['map'], candidates[idx]['position'])
             for indices in edges.values() for idx in indices}
    columns = sorted(set(cells.values()))
    rows = list(edges)
    n, real = len(rows), len(columns)
    matrix = np.full((n, real+n), np.inf)
    penalty = 1. + n*max((candidates[i]['path_cost_estimate_m'] for i in cells), default=0.)
    indices = {}
    for i, row in enumerate(rows):
        if row != required:
            matrix[i, real+i] = penalty
        for idx in edges[row]:
            col = columns.index(cells[idx])
            cost = candidates[idx]['path_cost_estimate_m']
            if cost < matrix[i, col]:
                matrix[i, col] = cost
                indices[i, col] = idx
    assignment = _lex_lsap(matrix, real)
    choices = {row: indices[i, col] for i, (row, col) in enumerate(zip(rows, assignment))
               if col < real}
    return choices, dict(scipy=scipy.__version__, columns=columns, rows=rows, wait_penalty=penalty,
                         assignment=assignment, matched=len(choices),
                         path_m=math.fsum(candidates[idx]['path_cost_estimate_m'] for idx in choices.values()))


def _solve(variant, obs, edges, commitments, radius, beta, required=None):
    if variant == 'A1':
        def nearest(idx):
            return obs['candidates'][idx]['path_cost_estimate_m'], idx
        return {i:min(indices, key=nearest) for i, indices in edges.items() if indices}, {}
    if variant == 'A2':
        return _greedy(obs, edges, commitments, radius, beta)
    if variant == 'A3':
        return _match(obs, edges, required)
    raise ValueError('Unknown EXP-05 variant')


def _conflict(obs, a, b):
    first, second = (obs['candidates'][i]['position'] for i in (a, b))
    if _cell(obs['map'], first) == _cell(obs['map'], second):
        return 'same_cell'
    if math.dist(first, second) < obs['goal_separation_m']:
        return 'endpoint'
    if tuple(sorted((a, b))) in obs['candidate_conflicts']:
        return 'route'
    return None


def _legal(mask):
    return tuple(slot_to_choice(i) for i in np.flatnonzero(mask))


def select_joint(observation, variant, *, radius=10., beta=.2):
    """Return the C0 JointAction and the JSON-ready raw/compatibility audit."""
    start = perf_counter()
    obs = observation
    robots, candidates = obs['robots'], obs['candidates']
    commitments = [r['target'] for r in robots if r['state'] in ('active', 'pending')
                   and r['target'] is not None]
    base = [_legal(_base_slot_mask(obs, row)) for row in range(len(robots))]
    edges = {i:tuple(c for c in choices if c >= 0) for i, choices in enumerate(base)
             if KEEP not in choices}
    intent, evidence = _solve(variant, obs, edges, commitments, radius, beta)
    raw = tuple(intent.get(i, KEEP if KEEP in choices else WAIT) for i, choices in enumerate(base))
    solved = perf_counter()
    conflicts = []
    for i, a in enumerate(raw):
        for j, b in enumerate(raw[:i]):
            conflict = _conflict(obs, b, a) if a >= 0 and b >= 0 else None
            if conflict:
                conflicts.append(dict(indices=(b, a), robots=(robots[j]['id'], robots[i]['id']),
                                      reason=conflict))

    prefix, records, retries = [], [], []
    for i, (robot, original) in enumerate(zip(robots, raw)):
        legal = _legal(slot_mask(obs, i, prefix))
        choice = original
        if original in legal:
            if original == KEEP:
                reason = 'keep'
            elif original >= 0:
                reason = 'accepted'
            elif obs.get('trigger') not in (None, robot['id']):
                reason = 'untriggered'
            else:
                reason = 'empty' if not edges[i] else 'reserved'
        else:
            conflicts_before = [_conflict(obs, prior, original) for prior in prefix
                                if prior >= 0 and original >= 0]
            reason = next((c for c in conflicts_before if c),
                          'wait_disallowed' if original == WAIT else 'maximum_participation')
            if WAIT in legal:
                choice = WAIT
            else:
                # Keep the prefix. Re-rank this row by distance or marginal utility.
                # For LSAP include the remaining rows, without replacing their raw intents.
                remaining = {i:legal}
                if variant == 'A3':
                    for j in edges:
                        if j > i:
                            remaining[j] = tuple(c for c in _legal(_base_slot_mask(obs, j, prefix)) if c >= 0)
                fixed = commitments + [candidates[c]['position'] for c in prefix if c >= 0]
                replacement, detail = _solve(variant, obs, remaining, fixed, radius, beta, required=i)
                choice = replacement[i]
                retries.append(dict(row=i, solver=detail))
        records.append(dict(robot=robot['id'], raw=original, choice=choice, legal=legal,
                            reason=reason, changed=choice != original))
        prefix.append(choice)
    action = JointAction(obs['decision_id'], obs['map_version'], tuple(prefix))
    return action, dict(variant=variant, raw_choices=raw, choices=action.choices, raw_conflicts=conflicts,
                        rows=records, solver=evidence, retries=retries,
                        raw_ms=(solved-start)*1000, admission_ms=(perf_counter()-solved)*1000)
