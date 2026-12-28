# TinyNav simulator tracking evidence

The upstream base is `e1a94d6a140163b9ce352ea00859fec60ad7fa9d`. Only the simulator controller, its launcher, documentation and tests changed. No hardware node changed. Normal launch leaves the added behavior disabled.

## Current controller (b59c477)

[Delayed path checks](replan/README.md) cover the timer reading odometry before the corresponding plan. In a [new set of 30 Gazebo trials](replan/gazebo/README.md), mean position RMSE was 14.12 cm in default mode and 4.33 cm with preview. The remaining sections record earlier revisions.

## Headless Gazebo (faef423)

[See the 30 runs, measured trajectories and reproduction instructions](gazebo/README.md). With simulator pose feedback on a flat plane, mean position RMSE went from 14.12 cm to 4.23 cm. This experiment uses the repository vehicle and drive plugin, without image processing or a physical robot.

## ROS 2 integration check

[Three Jazzy runs with real DDS delivery](ros2/README.md) cover both controller modes, input loss and SIGINT cleanup on the follow-up commit. The offline comparisons below are a separate experiment.

## Offline findings

- The seven offline tests passed. They cover angular wrap, camera offset, malformed inputs, replayed stamps, expiry, reverse, pivot, stop, saturation and tracking with disturbance.
- The upstream planning library and path publisher generated 424 cases across four headings and all 106 velocity pairs. On aligned measurements the largest absolute speed or yaw-rate discrepancy was below 1.5e-14. The camera's optical axis and the planar base use opposite signs for yaw.
- The original and patched node callbacks were replayed against the same 40 conditions. Position RMSE fell in 38 and tied in the two straight clean runs. In the most relevant subset, which re-anchors each plan to the measured vehicle pose, the mean of eight run RMSEs fell from 0.444 m to 0.340 m (23.3%).
- One tight left turn with jitter and measured-pose re-anchoring had a larger final error (0.807 m to 0.857 m) despite lower RMSE. The simulated yaw actuator delivered only 80% of the commanded rate. This caps its effective rate at 0.60 rad/s, below the 0.643 rad/s reference.
- No actual Gazebo, DDS, robot or GPU session ran. ROS message transport, node scheduling and the monotonic clock were stubbed. CPU-only tests used Python 3.12.16, NumPy 2.2.6, SciPy 1.18.1 and Numba 0.63.1. The environment differs from TinyNav's ROS image, which pins NumPy 1.26.1.

## Method

Each pair uses the same six-second nominal path, time steps and disturbance inputs. The simulated unicycle advances at 20 Hz. Nominal forward speed is 2/3 m/s. The four angular rates are -9/14, 0, 9/28 and 9/14 rad/s. The regular schedule refreshes odometry at 20 Hz and plans at 5 Hz. The jitter schedule varies odometry intervals between 50 and 100 ms and requests alternating plan intervals of 100, 250, 150 and 200 ms at the next observation. The tracker uses the first two published samples.

The first four scenarios reissue reference arcs starting on the nominal path. They test clean motion, a 0.12 m left displacement and -0.08 rad heading shock at two seconds, drive gains of 0.83 and 0.80, and both disturbances. The last scenario applies both disturbances and starts every replan at the measured vehicle pose. These are known lattice commands, without obstacle scoring or goal selection. Position RMSE uses all 121 sampled centre positions, including both endpoints, against the same unperturbed nominal motion.

## Files

- `comparison.png` presents the measured results. `metrics.json` and `summary.csv` hold the aggregates and individual runs. The replay also writes per-tick samples to `replay.csv`.
- `planner.log`, `tests.log`, `lint.log`, `launch.log` and `replay.log` record the checks. The launcher comparison intercepted the tmux arguments without starting tmux.
- The reproduction commands extract the original simulator controller from the upstream commit.

## Reproduction

Use a checkout of [the tested change](https://github.com/zhaoziting733-bot/tinynav/tree/b22ec44b4911d0d0b00847a9037ed5086d116262) with the dependencies above plus OpenCV and Matplotlib. From its root, create a new sibling directory named `tiny-test` for the scripts and their output.

```bash
git clone --single-branch --branch demo/simulator-preview https://github.com/zhaoziting733-bot/tinynav.git ../tiny-test
git show e1a94d6a140163b9ce352ea00859fec60ad7fa9d:tinynav/platforms/simulator_control.py > ../tiny-test/baseline.py
export PYTHONPATH="$PWD:$PWD/tests" ROBOT_TYPE=go2
export NUMBA_CACHE_DIR="$PWD/../tiny-test/numba" MPLCONFIGDIR="$PWD/../tiny-test/plot-config"
python -m unittest discover -s tests -p test_simulator_tracking.py -v
python ../tiny-test/real_planner.py
python ../tiny-test/replay.py
python ../tiny-test/report.py
```
