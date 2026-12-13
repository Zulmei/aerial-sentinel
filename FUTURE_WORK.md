# Future work

A ranked plan. Do the items roughly in this order: each makes the next one easier or safer. The older [ROADMAP.md](ROADMAP.md) holds the measurements from November 2026. Back to [HANDOVER.md](HANDOVER.md).

**Effort** is a guess for three people working part time: S = up to 2 weeks, M = 3 to 6 weeks, L = 7 to 15 weeks, XL = more than 15 weeks.

| # | Item | Prerequisites | Effort | Risk | Learning value |
|---|---|---|---|---|---|
| 1 | [Restore the baseline](#1-restore-the-baseline) | Brev credits, access | S to M | Medium | High |
| 2 | [Multi-person tracker](#2-multi-person-tracker) | 1, people who agree to be recorded | M | Low to medium | High |
| 3 | [ArduPilot in simulation](#3-ardupilot-in-simulation) | 1 | L | Medium | Very high |
| 4 | [Logging and replay](#4-logging-and-replay) | 1, private storage | M | Low | High |
| 5 | [Metric depth from one camera](#5-metric-depth-from-one-camera) | 4, some walks, a calibrated camera | L | High | Very high |
| 6 | [Learned flight controller](#6-learned-flight-controller) | 1, credits for training | L | High | Very high |
| 7 | [Better search patterns](#7-better-search-patterns) | 1 (4 helps) | S to M | Low | Medium |
| 8 | [Orin Nano on the unit](#8-orin-nano-on-the-unit) | 1, the board | M to L | Medium | High |
| 9 | [Serial link, propellers off](#9-serial-link-propellers-off) | 3, the drone's design | M | Medium | High |
| 10 | [Real flight on a tether](#10-real-flight-on-a-tether) | 3, 9, written approval from your institution | XL | Very high | Very high |

## 1. Restore the baseline

Follow the [rebuild steps](HANDOVER.md#rebuild-on-a-fresh-brev-instance), repeat one room sweep and one handheld walk, and correct the docs.
Also settle the jump guard question on a real walk ([JUMP_GUARD.md](https://github.com/Zulmei/aerial-sentinel/blob/aerial-sentinel-v2/JUMP_GUARD.md)), and record walks to a folder that survives.
**Done when** someone who did not write the steps has followed them from start to end.

## 2. Multi-person tracker

The prototype is in `aerial-sentinel-v2` and was never tried on a real walk ([TRACKER.md](https://github.com/Zulmei/aerial-sentinel/blob/aerial-sentinel-v2/TRACKER.md)).
Record 2 or 3 people on taped spots, then walking and crossing, and write down who was where. Measure missed people, double counts and swapped numbers.
**Done when** a walk with 3 people ends with 3 people on the map, and the error rate is written down.

## 3. ArduPilot in simulation

Replace the simulator's own flight controller with ArduPilot running as software (SITL), and send it MAVLink commands. The same commands can later drive a real flight controller.
The simulation is slower than real time, so both sides must share one clock.
**Done when** take-off, sweep and landing work, and a lost link or lost SLAM ends in a safe landing.

## 4. Logging and replay

Record the simulation's ROS topics, settings, code version and results of each run in one place. Check first whether the ROS 2 inside Isaac Sim includes `rosbag2`.
Log odometry and SLAM positions separately, and follow the privacy rules.
**Done when** a new user can repeat an old number with one command.

## 5. Metric depth from one camera

The designed drone carries an ordinary camera without a depth sensor. One camera cannot see absolute scale by itself, which is the hard part.
Start with `EVAL.md` on `aerial-sentinel-v2-mono`, and the separate repo `mono-metric-slam`, which needs its own access. Calibrate the Kinect first.
**Done when** the distance error against the Kinect is known for at least three walks, including bad cases.

## 6. Learned flight controller

Train hovering, then waypoints, with Isaac Lab, and compare with `drone_keyboard_flight.py` on the same path.
Use the Isaac Lab tag `v3.0.0-beta2`, which fits Isaac Sim 6.0. Training costs GPU hours and can fail quietly.
**Done when** one table compares both controllers. **Never use a learned controller on a real drone here.**

## 7. Better search patterns

The sweep flies straight lanes 2.4 m apart. Compare lanes, spirals and "go where you have not looked yet".
Simulation only, so it is a safe project for a small team.
**Done when** a table shows time, distance and people found per pattern, over several runs.

## 8. Orin Nano on the unit

Run detection **and** SLAM on the unit, without cloud or laptop. The old Jetson Nano cannot do this.
Use standalone cuVSLAM (there is a build for JetPack 6), not Isaac ROS 4, which lists Jetson Thor and not Orin. Check Kinect driver support early.
**Done when** a walk is mapped with the network cable unplugged.

## 9. Serial link, propellers off

Connect a companion computer to the Matek F405-TE with ArduPilot on a desk. Read attitude and battery first, then send the commands from item 3.
**Take the propellers off before you connect power, every time, and have a second person check.**
**Done when** the test follows a written checklist, and a pulled cable makes the controller react as planned.

## 10. Real flight on a tether

Last, and only with **written approval from your institution** for place, people and plan, checked FAA and local site rules, and a safety pilot who can take over by hand. Buy nothing for this before then.
Go in stages: propellers off, tethered hover by hand, tethered hover by autopilot. **Never fly over people.**
**Done when** there is a result of a tethered hover, or a written reason for stopping earlier. Both are good outcomes.

## Small first tasks

| Task | Needs | Time |
|---|---|---|
| Make the first two arguments of `nano_tunnel.sh` required, and remove its built-in address | Laptop | 1 h |
| Complete `.gitignore` | Laptop | 30 min |
| Correct the wrong comments | Laptop | 1 h |
| Run the tests on every pull request | Laptop | 2 h |
| Move `person_distance` out of `nano_kinect_people.py` and test it (Python 3.6) | Laptop | 3 h |
| Fix the **New map** mix-up, with a test | Laptop | 4 h |
| Count loop closures properly | Cloud | 3 h |
| Calibrate the Kinect's colour camera with a checkerboard | Nano, Kinect | 1 day |
| Measure where people land on the map, with tape on the floor | Everything, people | 1 day |

