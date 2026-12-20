"""Independent evaluator for the existing central /merge_map capture, online or archived."""
from collections import Counter
import json
from pathlib import Path

from tools.analyze_t95_views import load_reference, measure, sampled_map


START_NS = 20_000_000_000
BUDGET_NS = 120_000_000_000


def load_ready_reference(ready, repo):
    """Use the original world geometry and the three sealed spawn positions."""
    repo = Path(repo)
    scene = json.loads((repo / ready['scene_relative_phase']).read_text())
    starts = [[r['x'], r['y'], r['yaw']] for r in scene['robots']]
    if starts != ready['common_start_xy_yaw']:
        raise ValueError('Scene and work order disagree on the start poses')
    reference, edges = load_reference(repo / scene['world_relative_phase'],
                                      repo / 'assets/gazebo_models', [p[:2] for p in starts])
    if (int(reference.reference_free.sum()) != ready['reference']['cells']
            or edges != scene['reference_boundary_connections']):
        raise ValueError('Reachable reference or boundary differs from the work order')
    return reference


def measure_cdr(body, reference):
    # Import only in the evaluator, which uses the original ROS serialization environment.
    from nav_msgs.msg import OccupancyGrid
    from rclpy.serialization import deserialize_message

    return measure(sampled_map(deserialize_message(body, OccupancyGrid), reference), reference)


class CentralThresholds:
    """Consume the gateway's zero-based CDR sequence in receipt order. No ROS publisher."""

    def __init__(self, reference, start_ns=START_NS, budget_ns=BUDGET_NS, *, end_ns=None):
        self.reference = reference
        self.start_ns = start_ns
        self.deadline_ns = start_ns + budget_ns
        self.end_ns = self.deadline_ns if end_ns is None else min(self.deadline_ns, end_ns)
        self.t95 = self.t98 = None
        self.samples = self.quality_valid_samples = 0
        self.rejections = Counter()
        self._next_seq = 0
        self._last_ns = -1
        self._baseline = None
        self._sealed = False

    def _score(self, seq, stamp, body):
        value = measure_cdr(body, self.reference)
        self.samples += 1
        if not value['map_quality_valid']:
            self.rejections.update(value.get('map_quality_warnings') or ['insufficient_occupied_evidence'])
            return None
        self.quality_valid_samples += 1
        coverage = value['coverage']
        if coverage < .95:
            return None
        # Match View.observe()'s timestamp arithmetic and its zero-time baseline.
        hit = dict(seq=seq, cdr_file=f'{seq:06d}.cdr', capture_node_sim_ns=stamp,
                   elapsed_sim_s=max(0., stamp / 1e9 - self.start_ns / 1e9), coverage=coverage)
        if self.t95 is None:
            self.t95 = hit
        if coverage >= .98:
            self.t98 = hit
            return hit
        return None

    def seal_baseline(self):
        """Call only once all captures at or before the actual start are known."""
        self._sealed = True
        if self._baseline is None:
            return None
        last, self._baseline = self._baseline, None
        return self._score(*last)

    def observe(self, seq, capture_node_sim_ns, body):
        """Return evidence exactly once, on first valid T98, never on T95 alone."""
        if self.t98 is not None or capture_node_sim_ns > self.end_ns:
            return None
        if seq != self._next_seq or capture_node_sim_ns < self._last_ns:
            raise ValueError('Gap, duplicate sequence or clock regression in central captures')
        self._next_seq += 1
        self._last_ns = capture_node_sim_ns
        if capture_node_sim_ns <= self.start_ns:
            if self._sealed:
                raise ValueError('Late baseline sample after the start was sealed')
            self._baseline = (seq, capture_node_sim_ns, body)
            return None
        if not self._sealed:
            initial = self.seal_baseline()
            if initial is not None:
                return initial
        return self._score(seq, capture_node_sim_ns, body)

    def summary(self):
        """Finalize at the recorded stop boundary. Never report a post-T98 tail."""
        self.seal_baseline()
        if self.t98 is not None:
            status = 'reached'
        elif not self.quality_valid_samples:
            status = 'missing_data'
        elif self.end_ns < self.deadline_ns:
            status = 'not_reached_early_stop'
        else:
            status = 'not_reached_within_budget'
        return dict(status=status, t95=self.t95, t98=self.t98,
                    T95_s=self.t95['elapsed_sim_s'] if self.t95 else None,
                    T98_s=self.t98['elapsed_sim_s'] if self.t98 else None,
                    samples=self.samples, quality_valid_samples=self.quality_valid_samples,
                    quality_rejections=dict(self.rejections))


def audit_capture(capture, reference, start_ns=START_NS, budget_ns=BUDGET_NS, *, end_ns=None):
    """Re-evaluate the exact gateway CDRs through the inclusive stop/budget boundary."""
    capture = Path(capture)
    judge = CentralThresholds(reference, start_ns, budget_ns, end_ns=end_ns)
    index = capture / 'index.json'
    if not index.is_file():
        return judge.summary()
    manifest = json.loads(index.read_text())
    if (manifest['topic'] != '/merge_map' or manifest['flow'] != 89
            or (manifest['capture_side'], manifest['central_application_domain'])
            not in (('R', 92), ('C', 91))):
        raise ValueError('Expected the registered central application capture')
    for seq, row in enumerate(manifest['samples']):
        stamp = row['capture_node_sim_ns']
        if stamp > judge.end_ns:
            break
        if row['cdr_file'] != f'{seq:06d}.cdr':
            raise ValueError('Central CDR sequence disagrees with the capture index')
        if judge.observe(seq, stamp, (capture / row['cdr_file']).read_bytes()) is not None:
            break
    return judge.summary()
