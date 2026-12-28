# A new path after the odometry sample

Tested [b59c477](https://github.com/zhaoziting733-bot/tinynav/commit/b59c477072544751742b7d3b18799e699ea76f6c) against [faef423](https://github.com/zhaoziting733-bot/tinynav/commit/faef423ef960c95a10f819d53e95737a813aa64c). The preview controller first commanded straight motion at 0.5 m/s. After receiving that command the probe published a new path stamped with the most recent odometry time, without sending another observation. The new arc calls for 1/6 m/s and −0.4 rad/s.

## ROS 2 Jazzy

The [previous controller](before.log) held 0.5 m/s and 0 rad/s in all four messages received within 220 ms. The [updated controller](after.log) delivered the new command in 45.57, 44.44 and 44.40 ms. These are publish-to-receipt times in the probe process, including scheduling and DDS. Each run also checked continued output, input loss, recovery and clean shutdown. All nine offline unit tests passed.

To repeat, follow the [container instructions](../ros2/README.md#repeat) from each source revision. Replace the line that stages the probe and runner with this one.

```sh
cp ../tiny-media/replan/check_ros.py ../tiny-media/replan/run-container.sh "$stage/"
```

The controller runs in a separate process on isolated Linux amd64 with synthetic inputs. No physical robot was connected. The [new Gazebo trials](gazebo/README.md) use this revision. The [earlier Gazebo results](../gazebo/README.md) were collected separately on faef423.

## Offline path generator

The [planner check](planner.log) verified 106 lattice choices at four headings. The [delayed delivery check](late.log) exercised each choice after three different straight speeds. We counted any absolute speed or yaw rate error above 1e-8 on the first tick after the update. The prior implementation missed 1,068 of 1,272 updates. The fix missed zero. The check also requires identical commands for the next five ticks and a stop on expiry. These samples exercise the trajectory generator and path publisher with stubbed ROS transport.

From b59c477, with this evidence checkout in a sibling directory called `tiny-media`, use the [offline dependencies](../README.md#reproduction). The source checkout must contain the two earlier commits in its history.

```sh
set -eu
stage=$(mktemp -d)
cp ../tiny-media/replan/late.py ../tiny-media/real_planner.py ../tiny-media/replay.py "$stage/"
git show faef423ef960c95a10f819d53e95737a813aa64c:tinynav/platforms/simulator_tracking.py > "$stage/old_tracker.py"
git show e1a94d6a140163b9ce352ea00859fec60ad7fa9d:tinynav/platforms/simulator_control.py > "$stage/baseline.py"
export PYTHONPATH="$PWD:$PWD/tests" ROBOT_TYPE=go2
python "$stage/real_planner.py"
python "$stage/late.py"
python "$stage/replay.py"
python -c 'import pathlib,sys; assert pathlib.Path(sys.argv[1]).read_text() == pathlib.Path("../tiny-media/summary.csv").read_text()' "$stage/summary.csv"
```

All 40 paired replays reproduced the earlier summary after newline normalization. The full per-tick CSV also matched the original file byte for byte (SHA-256 `22c7fae0d3ce6bf5ccd917b7b1b036f19a4ba3041394f259d1a5d115a727a486`).

Developed and tested with OpenAI Codex assistance.
