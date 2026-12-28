# Simulator control over ROS 2 Jazzy

Tested controller [faef423](https://github.com/zhaoziting733-bot/tinynav/commit/faef423ef960c95a10f819d53e95737a813aa64c) with synthetic Path and Odometry messages. Python 3.12.3, NumPy 1.26.4, SciPy 1.13.1 and rmw_fastrtps_cpp ran in an offline Linux amd64 container. The test publisher and subscriber live in one process. The actual controller runs in a separate process for each mode. The topics are remapped to a test namespace. No robot, Gazebo world, camera driver, planner or GPU took part in this check.

On [the original PR revision](https://github.com/zhaoziting733-bot/tinynav/commit/b22ec44b4911d0d0b00847a9037ed5086d116262), stopping the controller via SIGINT raised an error because the ROS context had already shut down. The [failing test](before.log) checks the child's exit status. With the cleanup fix both modes exited with status 0 on all three runs. See the [unit and integration log](after.log).

| Run | Plan lost | Visual odometry lost | Median timer spacing |
| --- | ---: | ---: | ---: |
| 1 | 387.3 ms | 396.5 ms | 49.95 ms |
| 2 | 379.3 ms | 398.6 ms | 50.04 ms |
| 3 | 382.4 ms | 381.6 ms | 50.01 ms |

The two loss tests measure from the initial paired publication to the first zero Twist received by the probe, including scheduling and DDS delivery. The other input continues arriving every 40 ms. Source stamps advance by nanoseconds to keep their skew below the 350 ms threshold and isolate the monotonic receipt timeout. These are observations on one machine, not real-time guarantees.

The default node publishes a command from a path alone. Preview mode also needs odometry. The probe checks arc tracking, the sign and magnitude of a lateral correction, duplicate paths, invalid odometry, reverse, pivoting, stationary paths, recovery, bounded output and clean process exit.

## Repeat

From the root of the TinyNav PR checkout, with this evidence branch in a sibling directory named `tiny-media`, run the following on a host with Docker, Python and pip. Only the two scripts, one wheel, four source files and unit test enter the container. The extracted wheel stays in the temporary container.

```sh
set -eu
image=ros@sha256:885b17f20c86b1217a9d4f4caee65069828fa0141d8d64e1bb3b85fa8af61765
docker pull --platform linux/amd64 "$image"
stage=$(mktemp -d)
cp ../tiny-media/ros2/check_ros.py ../tiny-media/ros2/run-container.sh "$stage/"
python3 -m pip download --no-deps --only-binary=:all: --implementation cp --abi cp312 \
    --platform manylinux2014_x86_64 --python-version 3.12 -d "$stage" scipy==1.13.1
mkdir -p "$stage/tinynav/core" "$stage/tinynav/platforms" "$stage/tests"
cp tinynav/core/robot_specs.py tinynav/core/__init__.py "$stage/tinynav/core/"
cp tinynav/platforms/simulator_control.py tinynav/platforms/simulator_tracking.py "$stage/tinynav/platforms/"
cp tests/test_simulator_tracking.py "$stage/tests/"
tar -C "$stage" -cf - . | docker run --rm -i --platform linux/amd64 --network none \
    --memory=1400m --cpus=2 -w /tmp/tn "$image" bash -c 'tar xmf - && bash run-container.sh'
```

SciPy wheel SHA-256: `de3ade0e53bc1f21358aa74ff4830235d716211d7d077e340c7349bc3542e884`. The host staging directory contains the downloaded wheel and copied sources. The test was developed and run with OpenAI Codex assistance.
