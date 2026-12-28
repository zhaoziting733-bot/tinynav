"""One headless Gazebo trajectory trial. Run only in the offline test container."""
import json
import math
import os
import signal
import subprocess
import sys
import time
from contextlib import ExitStack, contextmanager
from pathlib import Path as File

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from scipy.spatial.transform import Rotation
from std_msgs.msg import Header
from tinynav.core.robot_specs import ROBOT_CONFIG

BASIS = Rotation.from_matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
SPEED = 2 / 3
DURATION = 4.0


def optical(x, y, yaw, camera=False):
    rot = Rotation.from_euler("z", yaw) * BASIS
    p = Pose()
    location = np.array([x, y, 0.0])
    if camera:
        location += rot.apply(ROBOT_CONFIG.cam_offset_3d)
    p.position.x, p.position.y, p.position.z = map(float, location)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, rot.as_quat())
    return p


def target(t, omega, offset):
    if not omega:
        return SPEED * t, offset, 0.0
    return SPEED * math.sin(omega * t) / omega, offset + SPEED * (1 - math.cos(omega * t)) / omega, omega * t


def plan(stamp, t, omega, offset):
    h = Header(frame_id="world", stamp=stamp)
    msg = Path(header=h)
    x, y, angle = target(t, omega, offset)
    # Same turn-then-move order and 10-step stride as the repository's lattice.
    for i in range(21):
        angle += omega * 0.1
        x += SPEED * 0.1 * math.cos(angle)
        y += SPEED * 0.1 * math.sin(angle)
        if i % 10 == 0:
            msg.poses.append(PoseStamped(header=h, pose=optical(x, y, angle)))
    return msg


@contextmanager
def child(args, name):
    with open(name + ".log", "w") as f:
        proc = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=f, stderr=f, start_new_session=True)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()


def trial(preview, omega, offset):
    ctl = [sys.executable, "-m", "tinynav.platforms.simulator_control", "--ros-args",
           "-r", "/cmd_vel:=/tn_drive", "-r", "/planning/trajectory_path:=/tn_plan",
           "-r", "/slam/odometry_visual:=/tn_visual"]
    if preview:
        ctl += ["-p", "use_preview_pid:=true"]
    bridge = ["ros2", "run", "ros_gz_bridge", "parameter_bridge",
              "/tn_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry",
              "/tn_drive@geometry_msgs/msg/Twist]gz.msgs.Twist"]
    with ExitStack() as stack:
        children = [
            stack.enter_context(child(["gz", "sim", "-s", "-r", "-v", "3", "isolated.sdf"], "gz")),
            stack.enter_context(child(bridge, "bridge")),
            stack.enter_context(child(ctl, "ctl")),
        ]
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        probe = rclpy.create_node("tn_gazebo_probe")
        stack.callback(probe.destroy_node)
        paths = probe.create_publisher(Path, "/tn_plan", 10)
        odom = probe.create_publisher(Odometry, "/tn_visual", 10)
        state, commands, log = [], [], []
        probe.create_subscription(Odometry, "/tn_truth", state.append, 50)
        probe.create_subscription(Twist, "/tn_drive", lambda m: commands.append((m.linear.x, m.angular.z)), 20)

        start = time.monotonic()

        def pump():
            if any(p.poll() is not None for p in children):
                raise RuntimeError(f"child exited {[p.poll() for p in children]}")
            if time.monotonic() - start > 25:
                raise TimeoutError(f"truth={len(state)}, cmds={len(commands)}, path subscribers="
                                   f"{paths.get_subscription_count()}, drive subs={probe.count_subscribers('/tn_drive')}")
            rclpy.spin_once(probe, timeout_sec=0.08)

        while not (len(state) >= 35 and paths.get_subscription_count() and
                   (not preview or odom.get_subscription_count()) and
                   probe.count_publishers("/tn_drive") and probe.count_subscribers("/tn_drive")):
            pump()
        warm = time.monotonic() + 0.35
        while time.monotonic() < warm:
            pump()
        state.clear()
        commands.clear()
        t0 = None
        due = last = 0
        while True:
            pump()
            if not state:
                continue
            m = state[-1]
            state.clear()
            ns = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
            if t0 is None:
                t0 = ns
            if ns <= last:
                continue
            last = ns
            t = (ns - t0) / 1e9
            q = m.pose.pose.orientation
            yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("xyz")[2]
            x, y = m.pose.pose.position.x, m.pose.pose.position.y
            if t <= DURATION:
                if ns >= t0 + due:
                    paths.publish(plan(m.header.stamp, t, omega, offset))
                    due += 200_000_000
                if preview:
                    meas = Odometry(header=Header(frame_id="world", stamp=m.header.stamp), child_frame_id="camera")
                    meas.pose.pose = optical(x, y, yaw, camera=True)
                    odom.publish(meas)
            tx, ty, _ = target(t, omega, offset)
            vx, wz = commands[-1] if commands else (0, 0)
            log.append((t, x, y, float(yaw), tx, ty, vx, wz))
            if t >= DURATION:
                break
        obs = np.array(log)
        if len(obs) < 90 or not np.isfinite(obs).all() or not commands or obs[-1, 1] < 0.5:
            raise AssertionError((len(obs), len(commands), log[:1], log[-1:]))
        # Uniform 20 Hz samples, regardless of delivery jitter.
        grid = np.linspace(0, DURATION, 81)
        xx, yy = [np.interp(grid, obs[:, 0], obs[:, col]) for col in [1, 2]]
        tx, ty, _ = np.array([target(t, omega, offset) for t in grid]).T
        errors = np.hypot(xx - tx, yy - ty)
        print("DATA", json.dumps({"preview": preview, "turn": omega, "offset": offset, "count": len(obs),
                                      "commands": len(commands), "rmse": float(np.sqrt(np.mean(errors**2))),
                                      "final": float(errors[-1]), "xy": list(zip(xx.tolist(), yy.tolist()))}), flush=True)


if __name__ == "__main__":
    try:
        trial(bool(int(sys.argv[1])), float(sys.argv[2]), float(sys.argv[3]))
    except Exception:
        for stem in ("gz", "bridge", "ctl"):
            p = File(stem + ".log")
            if p.exists():
                print(stem, p.read_text(errors="replace")[-1650:])
        raise
