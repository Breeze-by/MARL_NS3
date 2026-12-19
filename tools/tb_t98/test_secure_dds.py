"""Real Fast DDS participants in a disposable, isolated network and tmpfs."""
import os
import subprocess
import sys
import time
import unittest

from . import secure_dds, test_gateway


def reader():
    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node(os.environ['READER'])
    received = []
    node.create_subscription(String, '/tb1/identity_check', received.append, 10)
    end = time.monotonic()+3
    while not received and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    matched = node.count_publishers('/tb1/identity_check')
    print(os.environ['READER'], 'matched', matched, 'received', len(received))
    node.destroy_node()
    rclpy.shutdown()
    if os.environ['READER'] == 'trusted':
        if not received or received[0].data != 'test':
            raise AssertionError('Trusted DDS traffic did not arrive')
    elif matched or received:
        raise AssertionError('Unexpected peer joined the protected domain')


class SecureDDSTest(unittest.TestCase):
    def test_enforced_domain_identity(self):
        test_gateway.GatewayTests.isolated(
            'from tools.tb_t98.test_secure_dds import SecureDDSTest; SecureDDSTest().exercise()')

    def exercise(self):
        import rclpy
        from std_msgs.msg import String

        root = secure_dds.ROOT
        secure_dds.create(root)
        secure_dds.create('/tmp/other')
        self.assertEqual(len({(p/'public/ca.cert.pem').read_bytes() for p in root.iterdir()}), 5)
        self.assertTrue(all(not (p/'private').exists() for p in root.iterdir()))
        with secure_dds.domain_security(93):
            rclpy.init()
            node = rclpy.create_node('test_writer')
        pub = node.create_publisher(String, '/tb1/identity_check', 10)
        # Same domain and topic in every case. Only the identity changes.
        readers = [subprocess.Popen(
            [sys.executable, '-B', '-c', 'from tools.tb_t98.test_secure_dds import reader; reader()'],
            env=dict(os.environ, READER=name, **settings)) for name, settings in (
                ('trusted', secure_dds.security_env(root, 93)),
                ('foreign_ca', secure_dds.security_env('/tmp/other', 93)),
                ('unsigned', dict(ROS_DOMAIN_ID='93', ROS_SECURITY_ENABLE='false')))]
        while any(process.poll() is None for process in readers):
            pub.publish(String(data='test'))
            rclpy.spin_once(node, timeout_sec=.05)
        node.destroy_node()
        rclpy.shutdown()
        self.assertEqual([process.returncode for process in readers], [0, 0, 0])
