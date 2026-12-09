"""Audit actual stage-v2 PPO inference from the retained HQ trace and ledger."""

from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'workspace/src/multi_robot_exploration'))
from multi_robot_exploration.joint import choice_to_slot, slot_mask


def actual_ppo(case, ready, proof):
    """Verify the owned HQ and return a JSON-ready witness for its actual forwards."""
    controller = case.resolve() / 'controller'
    required = ('base26_frozen_ppo_applied', 'room_counterflow_applied', 'rl_checkpoint_bound')
    plain = ('traditional_real_decision', 'room_plain_selector_applied', 'room_plain_selector_action')
    found = {key: [] for key in (*required, *plain, 'rl_real_inference')}
    with (controller / 'allocation-events.jsonl').open() as stream:
        for line in stream:
            if any(key in line for key in found):
                event = json.loads(line)
                if event['kind'] in found:
                    found[event['kind']].append(event)

    if any(len(found[key]) != 1 for key in required) or any(found[key] for key in plain):
        raise RuntimeError('Expected one PPO, route coordination and checkpoint marker and exclusive PPO selection.')
    marker, = found['base26_frozen_ppo_applied']
    coordination, = found['room_counterflow_applied']
    owner, = proof['source_freshness_owned_roles']['HQ']
    if (marker['pid'] != owner or marker['revision'] != 'frozen-ppo-v1.1.0' or marker['device'] != 'cpu'
            or marker['evaluation_mode'] is not True or marker['model_class'] != 'ActorCritic'
            or coordination['pid'] != owner or coordination['revision'] != 'room-counterflow-v1'):
        raise RuntimeError('No exclusive owned frozen CPU PPO and V4 route coordination witness.')

    with (controller / 'ledger.jsonl').open() as stream:
        ledger = [json.loads(line) for line in stream]
    loaded, = [row['details'] for row in ledger if row['operation'] == 'checkpoint_loaded']
    model, = [row['details'] for row in ledger if row['operation'] == 'rl04_ros_model_bound']
    checkpoint, = found['rl_checkpoint_bound']
    expected = '/mnt/' + ready['checkpoint_relative_phase']
    if (model['sha256'] != ready['checkpoint_sha256'] or checkpoint['checkpoint_sha256'] != model['sha256']
            or model['checkpoint'] != expected or checkpoint['checkpoint'] != expected or loaded['path'] != expected
            or loaded['restore_rng'] is not False):
        raise RuntimeError('Owned HQ checkpoint load differs from the frozen PPO binding.')

    counts = Counter()
    for row in ledger:
        counts.update(row['delta'])
    rows = found['rl_real_inference']
    if (not rows or counts['policy_forward'] != len(rows) or counts['policy_forward_samples'] != len(rows)
            or any(count for key, count in counts.items() if 'optimizer' in key or 'backward' in key)):
        raise RuntimeError('Actual frozen CPU PPO forward counts disagree with the recorded decisions.')

    trace = controller / 'policy-trace'
    mounted_trace = Path('/mnt') / trace.relative_to(REPO)
    for sequence, event in enumerate(rows, 1):
        decision = event['decision_id']
        filename = f'{sequence:04d}.npz'
        if (event['arm'] != 'rl' or event['nn_forward_expected'] != 1 or event['sequence'] != sequence
                or event['inference_sequence'] != sequence or event['wall_ns'] < marker['wall_ns']
                or Path(event['input_npz']) != mounted_trace / filename):
            raise RuntimeError(f'Actual PPO trace provenance differs for decision {decision}.')

        observation = event['observed_state_and_candidates']
        choices = event['choices']
        original_masks = np.stack([slot_mask(observation, row, choices[:row]) for row in range(3)])
        slots = np.array([choice_to_slot(choice) for choice in choices])
        with np.load(trace / filename, allow_pickle=False) as data:
            inputs, masks, chosen = data['encoded_inputs'], data['conditional_masks'], data['slots']
            logits, critic = data['raw_logits'], data['raw_value']
            if (observation['joint_assignment_rule'] != 'maximum-participation-v1'
                    or inputs.shape != (701,) or not np.isfinite(inputs).all() or not bool(data['model_output_available'])
                    or not np.array_equal(original_masks, event['actual_conditional_masks'])
                    or not np.array_equal(original_masks, masks) or not np.array_equal(slots, chosen)
                    or not original_masks[np.arange(3), slots].all()
                    or logits.shape != (1, 3, 17) or critic.shape != (1,) or not np.isfinite(logits).all()
                    or not np.isfinite(critic).all()
                    or not np.array_equal(np.where(masks, logits[0], -np.inf).argmax(axis=1), chosen)
                    or float(critic[0]) != event['value']):
                raise RuntimeError(f'Recorded PPO actor, critic, observation or masks differ for decision {decision}.')

    return dict(application=marker, coordination=coordination, checkpoint=model['checkpoint'],
        checkpoint_sha256=model['sha256'], actual_policy_events=len(rows), actual_cpu_forward_calls=counts['policy_forward'],
        actual_nn_forward_outputs=len(rows), verified_actor_and_critic=len(rows), optimizer_steps=0,
        inference_samples=counts['policy_forward_samples'], encoded_dimension=701, exact_original_conditional_masks=True,
        masked_argmax_matches=True)
