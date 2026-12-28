# Headless Gazebo tracking comparison

[TinyNav PR #330](https://github.com/UniflexAI/tinynav/pull/330) · [Controller revision faef423](https://github.com/zhaoziting733-bot/tinynav/commit/faef423ef960c95a10f819d53e95737a813aa64c)

The comparison uses the actual Gazebo differential-drive model, the ROS 2 bridge and the two launch modes of the same controller. The position feedback comes from the simulator. It is an isolated control experiment with perfect pose measurements.

Preview PID reduced the position RMSE in **15 of 15 paired trials**. The mean of the individual trial RMSEs fell from **14.12 cm to 4.23 cm** (70.0%). This is the relative change between the two means. The scenario values below average three trials per mode.

| Scenario | Default RMSE (cm) | Preview RMSE (cm) |
| --- | ---: | ---: |
| Straight | 3.68 | 1.03 |
| Straight + offset | 12.55 | 5.64 |
| Left | 14.39 | 1.92 |
| Left + offset | 23.66 | 6.48 |
| Right + offset | 16.34 | 6.08 |

The offset cases start 12 cm from the reference. See [all 30 trials](trials.csv), [sampled positions](positions.csv) and [raw output](paired.log).

![Measured position errors and left-turn paths](comparison.png)

## What ran

- Gazebo Sim 8.16.0, ROS 2 Jazzy, Linux amd64, Python 3.12.3, NumPy 1.26.4 and SciPy 1.13.1. Each run starts a fresh server, bridge and controller. The Docker container has no external network or host mounts. No robot or camera is connected.
- `scene.py` keeps the original `vehicle_blue` links, contacts, wheel joints, inertias, drive dimensions, ground and physics from [robot_scene.sdf](https://github.com/zhaoziting733-bot/tinynav/blob/faef423ef960c95a10f819d53e95737a813aa64c/tool/simulator/robot_scene.sdf). It omits the depot, graphics, sensors and keyboard shortcuts, remaps the drive topic and adds a 50 Hz ground-truth OdometryPublisher. No world assets are downloaded.
- `trial.py` sends the same nominal paths at 5 Hz to both modes. The target moves at 2/3 m/s with a yaw rate of 0 or ±9/28 rad/s. A 12 cm lateral offset means the reference starts beside the vehicle, on the turn side for arcs. The arc segments follow the planner's turn-then-advance integration, sampling poses 0, 10 and 20. The accuracy reference is the continuous analytical arc. This test does not run path selection, the perception stack or obstacle avoidance.
- The default controller acts on the path alone. Preview PID receives the simulated pose transformed to the optical frame with the controller's configured GO2 camera offset. The same measured world pose is used for scoring both modes. Commands reach Gazebo through `ros_gz_bridge`. These results include controller timing and transport differences between the modes. They cannot establish behavior with visual odometry noise, changing route selection or physical hardware.
- Each trial spans four seconds of simulation time including startup from rest. XY positions are linearly resampled at 20 Hz including both endpoints. `summary.py` reconstructs the analytic target, checks all 81 samples per trial against the reported error metrics, and writes `positions.csv` and `trials.csv`. The second repeat runs preview first. Results can vary with scheduling.

## Reproduce

Use the PR checkout at the revision above. Place this directory next to the checkout as `../gazebo`. The input tar stream contains only the controller files, the repository scene, the harness and the SciPy wheel.

```bash
set -euo pipefail
image=docker.io/osrf/ros@sha256:3c8a652de26558a0a734e9f191a56d743fcb2e6c98139587b81f3d1e8888b27c
docker pull --platform linux/amd64 "$image"
stage=$(mktemp -d)
cp ../gazebo/{trial.py,scene.py,run.sh} tool/simulator/robot_scene.sdf "$stage/"
mkdir -p "$stage/tinynav/core" "$stage/tinynav/platforms"
cp tinynav/core/{robot_specs,__init__}.py "$stage/tinynav/core/"
cp tinynav/platforms/{simulator_control,simulator_tracking}.py "$stage/tinynav/platforms/"
python3 -m pip download --no-deps --only-binary=:all: --implementation cp --abi cp312 \
    --platform manylinux2014_x86_64 --python-version 3.12 -d "$stage" scipy==1.13.1
tar -C "$stage" -cf - . | docker run --rm -i --platform linux/amd64 --network none \
    --memory=2600m --cpus=3 -w /tmp/bench "$image" bash -c 'tar xmf - && bash run.sh' \
    | tee "$stage/paired.log"
cp ../gazebo/{summary.py,chart.py} "$stage/"
python3 "$stage/summary.py"
# Optional plot, using NumPy and Matplotlib
python3 "$stage/chart.py"
```

The original scene SHA-256 is `b908d62cfbc22f2b436d48e278379a48b4147e47dc01014c6caca7b82feccfb6`. The SciPy wheel SHA-256 is `de3ade0e53bc1f21358aa74ff4830235d716211d7d077e340c7349bc3542e884`. Staged files remain in the temporary directory for inspection. OpenAI Codex assisted with implementation, testing and analysis.
