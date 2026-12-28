"""Check the real simulator control node via ROS 2 in an isolated test container."""
import itertools
import math
import os
import signal
import subprocess
import sys
import time
from statistics import median

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.utilities import get_rmw_implementation_identifier
from scipy.spatial.transform import Rotation
from std_msgs.msg import Header
from tinynav.core.robot_specs import ROBOT_CONFIG

# Both ends use test-only topics, including the velocity output.
PREFIX = f"/tn_smoke_{os.getpid()}"
TOPICS = ["/planning/trajectory_path", "/slam/odometry_visual", "/cmd_vel"]
BASIS = Rotation.from_matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])


def pose(x, y, yaw, camera=False):
    rot = Rotation.from_euler("z", yaw) * BASIS
    xyz = np.array([x, y, 0.0])
    if camera:
        xyz += rot.apply(ROBOT_CONFIG.cam_offset_3d)
    p = Pose()
    p.position.x, p.position.y, p.position.z = map(float, xyz)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, rot.as_quat())
    return p


def messages(stamp, speed=0.5, turn=0.0, side=0.0):
    h = Header(frame_id="world")
    h.stamp.sec, h.stamp.nanosec = divmod(stamp, 10**9)
    path = Path(header=h)
    # PlanningNode retains poses 0 and 10 after integration.
    x = y = yaw = 0.0
    for idx in range(11):
        yaw += 0.1 * turn
        x += 0.1 * speed * math.cos(yaw)
        y += 0.1 * speed * math.sin(yaw)
        if idx in (0, 10):
            path.poses.append(PoseStamped(header=h, pose=pose(x, y, yaw)))
    odom = Odometry(header=h, child_frame_id="camera")
    odom.pose.pose = pose(0.0, side, 0.0, camera=True)
    return path, odom


def trial(preview):
    name = "preview" if preview else "default"
    args = [sys.executable, "-m", "tinynav.platforms.simulator_control", "--ros-args"]
    for topic in TOPICS:
        args.extend(["-r", f"{topic}:={PREFIX}/{name}{topic}"])
    if preview:
        args.extend(["-p", "use_preview_pid:=true"])
    node = rclpy.create_node("tn_probe_" + name)
    plan_topic, odom_topic, cmd_topic = [PREFIX + "/" + name + t for t in TOPICS]
    plans = node.create_publisher(Path, plan_topic, 10)
    observations = node.create_publisher(Odometry, odom_topic, 10)
    received = []

    def record(cmd):
        received.append((time.monotonic(), cmd.linear.x, cmd.angular.z))

    node.create_subscription(Twist, cmd_topic, record, 10)
    proc = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)

    def pump(seconds):
        end = time.monotonic() + seconds
        while (remaining := end - time.monotonic()) > 0:
            rclpy.spin_once(node, timeout_sec=min(0.03, remaining))
            if proc.poll() is not None:
                raise RuntimeError(f"controller exited with code {proc.returncode}")

    def expect(label, v, w, timeout=0.32):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            pump(0.01)
            for t, x, y in received:
                if abs(x - v) < 1e-6 and abs(y - w) < 1e-6:
                    print(f"PASS {name} {label}: {x:.5f}, {y:.5f}", flush=True)
                    return t
        raise AssertionError((name, label, (v, w), received[-5:]))

    def publish(sec, speed=0.5, turn=0.0, side=0.0):
        pair = messages(sec * 10**9, speed, turn, side)
        received.clear()
        plans.publish(pair[0])
        observations.publish(pair[1])

    try:
        deadline = time.monotonic() + 12
        while not (plans.get_subscription_count() and node.count_publishers(cmd_topic)
                   and (not preview or observations.get_subscription_count())):
            if time.monotonic() > deadline:
                raise RuntimeError("DDS discovery timed out")
            pump(0.05)
        pump(0.18)
        if not preview:
            assert not observations.get_subscription_count()
            assert not received
            plans.publish(messages(1)[0])
            expect("path alone", 0.5, 0.0, 1.0)
            pump(0.13)
            assert len(received) == 1
            return

        assert received and all((x, y) == (0, 0) for _, x, y in received)
        received.clear()
        plans.publish(messages(2)[0])
        pump(0.14)
        assert received and all((x, y) == (0, 0) for _, x, y in received)
        print("PASS preview initial stop and missing odometry", flush=True)

        publish(3, turn=0.35)
        expect("arc", 0.5, 0.35)
        received.clear()
        plans.publish(messages(3)[0])
        expect("duplicate plan stop", 0.0, 0.0)
        publish(4, side=0.05)
        expect("lateral correction", 0.5, -2.4 * 0.05 / 0.35)
        received.clear()
        wrong = messages(5)[1]
        wrong.child_frame_id = "invalid"
        observations.publish(wrong)
        expect("bad odometry stop", 0.0, 0.0)
        for s, label, x, y in [(6, "recovery", 0.4, 0.0), (7, "reverse", -0.3, 0.0),
                               (8, "pivot", 0.0, -0.4), (9, "stationary", 0.0, 0.0)]:
            publish(s, x, y)
            expect(label, x, y)

        # Delay a fresh plan until after the timer consumed its observation.
        # The initial straight arc is 0.025 m behind the sample at t + 0.05.
        first = messages(9_200_000_000)[0]
        for item in first.poses:
            item.pose.position.x -= 0.025
        replacement, sample = messages(9_250_000_000, 1 / 6, -0.4)
        received.clear()
        plans.publish(first)
        observations.publish(sample)
        expect("before replan", 0.5, 0.0)
        received.clear()
        sent = time.monotonic()
        plans.publish(replacement)
        updated = expect("same-frame replan", 1 / 6, -0.4, 0.22)
        print(f"replan response {(updated - sent) * 1000:.2f} ms", flush=True)
        received.clear()
        pump(0.08)
        assert received and all(abs(v-1/6) < 1e-6 and abs(w+0.4) < 1e-6 for _, v, w in received)

        # Hold one input fresh and allow only the other one to time out.
        for sec, missing in [(10, "plan"), (11, "odometry")]:
            # Move source stamps by nanoseconds to keep their skew far below
            # 350 ms even after one stream goes quiet for 650 ms of wall time.
            stamp = sec * 10**9
            received.clear()
            first_plan, first_odom = messages(stamp)
            if missing == "odometry":
                first_odom = messages(stamp + 1000)[1]
                first_odom.pose.pose = pose(0.0000005, 0.0, 0.0, camera=True)
            start = time.monotonic()
            plans.publish(first_plan)
            observations.publish(first_odom)
            expect("resume before loss of " + missing, 0.5, 0.0)
            received.clear()
            step = 0
            while time.monotonic() - start < 0.65:
                step += 1
                path, odom = messages(stamp + step)
                if missing == "plan":
                    observations.publish(odom)
                else:
                    plans.publish(path)
                pump(0.04)
            stops = [t - start for t, x, y in received if x == y == 0.0]
            assert stops and all(x == y == 0.0 for _, x, y in received[-3:])
            assert 0.30 < stops[0] < 0.58, stops
            print(f"PASS preview {missing} loss: first zero after {stops[0] * 1000:.1f} ms", flush=True)

        publish(12)
        expect("resume after loss", 0.5, 0.0)
        received.clear()
        for j in range(1, 23):
            path, odom = messages(12 * 10**9 + j * 50_000_000)
            plans.publish(path)
            observations.publish(odom)
            pump(0.05)
        times = [t for t, _, _ in received]
        assert len(times) >= 17
        spacing = median(b - a for a, b in itertools.pairwise(times))
        assert 0.035 < spacing < 0.065
        assert all(math.isfinite(v + w) and abs(v) <= ROBOT_CONFIG.max_linear_vel
                   and abs(w) <= ROBOT_CONFIG.max_angular_vel for _, v, w in received)
        print(f"PASS preview timer: {len(times)} samples, median {spacing * 1000:.2f} ms", flush=True)
    finally:
        node.destroy_node()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        status = proc.wait(timeout=5)
        if status:
            raise RuntimeError(f"{name} controller exited with code {status} after SIGINT")
        print(f"PASS {name} clean SIGINT exit", flush=True)


if __name__ == "__main__":
    print(os.environ["ROS_DISTRO"], get_rmw_implementation_identifier(), ROBOT_CONFIG.name, flush=True)
    rclpy.init()
    try:
        trial(False)
        trial(True)
    finally:
        rclpy.shutdown()
