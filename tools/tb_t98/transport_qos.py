"""Bounded queues for the isolated Waffle transport only."""
from unittest.mock import patch

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


# One mask every 0.1 simulation seconds. Include both ends of the guard's
# 0.6-second receipt window. The consumer still latches only the latest map.
from tools.tb_t98.motion import MASK_MAX_AGE_NS
MASK = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1 + MASK_MAX_AGE_NS // 100_000_000,
                  reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# One mask period at up to 1 kHz. At the fixed pace this spans 400 ms of
# host time. With depth 10, tbiso20a missed feedback during a 70 ms gap.
FEEDBACK = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                      reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)

# Retain one goal's accepted, executing, canceling and terminal updates even
# if they arrive in the same executor turn. Do not alter Nav2's own QoS.
STATUS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=4,
                    reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


if __name__ == '__main__':
    import bound_peer

    # Only the bound envelope publisher constructs a QoSProfile in this
    # module. Health, grid generation and the inherited ROS inputs are unchanged.
    with patch.object(bound_peer, 'QoSProfile', return_value=MASK):
        bound_peer.main()
