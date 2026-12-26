"""Exercise actual Wi-Fi release and audit paths without starting a simulation."""
from collections import deque
from functools import partial
import unittest

from tools.tb_wifi import audit, transport
from . import map_delay


class MapWaitTest(unittest.TestCase):
    def test_order_and_drain(self):
        start = map_delay.START_NS
        delay = 5_000_000_000
        frames = [dict(sequence=i,tcp_channel=1,flow=flow,due_monotonic_ns=0,
                       capture_sim_ns=start-(i==1),wifi_step_ns=start+1)
                  for i,flow in enumerate((21,21,22,220,21),1)]
        pending = deque((1,row) for row in frames)
        arrivals = {i:i for i in (1,3,4)}
        def release(t,phase='open_ingress'):
            return transport.release_channels(pending,arrivals,start+t,phase,
                defer=partial(map_delay.wait,delay_ns=delay))

        self.assertEqual(release(1),[1])  # Preflight, then missing TCP receipt.
        arrivals[2] = 2
        self.assertEqual(release(2),[3,4])  # No delay on odometry or goals.
        arrivals[5] = 5
        self.assertEqual(release(4),[])
        self.assertEqual(release(delay+1),[])
        self.assertEqual(release(delay+2),[2])
        self.assertEqual(release(delay+3,'closing_drain'),[5])
        self.assertFalse(pending or arrivals)
        events = [dict(meta=dict(native_id=i,tcp_channel=1,endpoint_receive_monotonic_ns=t),
                       monotonic_ns=t) for t,i in enumerate((1,3,4,2,5))]
        self.assertEqual(audit.check_dispatch(frames,events,map_delay.MAPS),[4])
        with self.assertRaises(ValueError):
            audit.check_dispatch(frames,events)
        end = start+delay+3
        result = map_delay.verify(frames,end,delay)
        self.assertEqual(result['added_s']['mean'],5.)
        self.assertEqual(result['flushed_early_after_stop'],1)
        frames[-1]['release_phase'] = 'open_ingress'
        with self.assertRaisesRegex(ValueError,'Incorrect map wait'):
            map_delay.verify(frames,end,delay)

    def test_zero_wait(self):
        start = map_delay.START_NS
        for flow in map_delay.MAPS:
            row = dict(flow=flow,capture_sim_ns=start)
            self.assertFalse(map_delay.wait(row,start+10,'open_ingress',delay_ns=0))
            self.assertEqual(row['map_due_sim_ns'],start+10)
