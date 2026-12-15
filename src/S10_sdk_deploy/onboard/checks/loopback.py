"""Run only inside a disconnected, loopback-only Linux network namespace."""
from pathlib import Path
import os
import signal
import subprocess
import sys
import time


def run():
    if set(os.listdir('/sys/class/net')) != {'lo'}:
        raise RuntimeError('Test requires an isolated, loopback-only network namespace')
    import rclpy
    from drdds.msg import BatteryData, BatteryDataValue, JointsData, JointsDataCmd, ImuData, Steer
    from std_msgs.msg import String

    if len(sys.argv) != 2:
        raise SystemExit('Pass the root of the candidate workspace')
    work = Path(sys.argv[1]).resolve()
    prefix = work / 'install/s10_onboard'
    exe = work / 'build/s10_onboard/middleware/s10_loopback'
    os.environ.update(ROS_DOMAIN_ID='94', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env = dict(os.environ)
    for k, path in [('LD_LIBRARY_PATH', prefix / 'lib'), ('AMENT_PREFIX_PATH', prefix)]:
        # The C++ process must resolve drdds against the candidate only.
        env[k] = str(path) + ':/opt/ros/jazzy' + ('/lib' if k == 'LD_LIBRARY_PATH' else '')
    rclpy.init()
    n = rclpy.create_node('s10_verifier')
    received = []
    n.create_subscription(JointsDataCmd, '/s10_qa/ack', received.append, 10)
    j = JointsData()
    j.header.stamp.sec, j.header.stamp.nanosec = 12, 500_000_000
    j.data.joints_data[15].data_id = 428
    i = ImuData()
    i.data.acc_z = 8.5
    s = Steer()
    s.data.yaw = -.125
    b = BatteryData()
    b.data = [BatteryDataValue(battery_level=83, battery_temperature=[22., 23.])]
    pairs = [(n.create_publisher(type(msg), '/s10_qa/' + name, 10), msg)
             for name, msg in [('joints', j), ('imu', i), ('power', b), ('steer', s),
                               ('key', String(data='test-回环'))]]
    peer = subprocess.Popen([exe], env=env)
    try:
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline and peer.poll() is None and not received:
            for pub, msg in pairs:
                if msg is b:
                    pub.publish(BatteryData())
                pub.publish(msg)
            rclpy.spin_once(n, timeout_sec=.06)
        if not received:
            raise RuntimeError(f'no response, peer exit status {peer.poll()}')
        ack = received[0]
        assert ack.header.frame_id == 63 and ack.data.joints_data[15].data_id == 429
        time.sleep(.25)
        peer.send_signal(signal.SIGINT)
        assert peer.wait(timeout=3) == 0
        print('PASS: five input topics, empty and populated battery, typed reply, unsubscribe, SIGINT')
    finally:
        if peer.poll() is None:
            peer.kill()
            peer.wait()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    run()
