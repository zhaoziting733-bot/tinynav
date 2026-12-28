# Gazebo results for the delayed replan fix

[TinyNav #330](https://github.com/UniflexAI/tinynav/pull/330) at [b59c477](https://github.com/zhaoziting733-bot/tinynav/commit/b59c477072544751742b7d3b18799e699ea76f6c).

Preview PID reduced position RMSE in **15 of 15 paired trials**. Mean per-trial RMSE changed from **14.12 cm to 4.33 cm** (69.4% lower). Each row averages three trials per mode.

| Scenario | Default RMSE (cm) | Preview RMSE (cm) |
| --- | ---: | ---: |
| Straight | 3.68 | 1.28 |
| Straight + offset | 12.55 | 5.60 |
| Left | 14.39 | 1.98 |
| Left + offset | 23.66 | 6.67 |
| Right + offset | 16.34 | 6.11 |

![Mean errors and measured trajectories](comparison.png)

The [raw run log](paired.log), [trial metrics](trials.csv) and [2,430 resampled positions](positions.csv) come from a new set of 30 four-second trials on the same isolated ROS 2 Jazzy and Gazebo Sim 8.16.0 setup. Each pair used the same reference. The middle repetition ran preview first. Timing and scheduling vary between runs.

For reproduction, use b59c477 as the PR checkout and follow the [original instructions](../../gazebo/README.md#reproduce) with the unchanged [scripts](../../gazebo). Use Python 3.10 or newer for the summary. The stock vehicle runs on a flat plane with simulator ground truth converted to the configured optical frame. No cameras, visual SLAM, obstacle avoidance or physical hardware were tested.

This compares the two controller modes on b59c477. The [input-order regression](../README.md) is tested separately with synthetic messages. The [earlier physics results](../../gazebo/README.md) remain available for faef423.

Developed and tested with OpenAI Codex assistance.
