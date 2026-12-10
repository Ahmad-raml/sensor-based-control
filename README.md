# NLESO + NTSMC trajectory tracking for TurtleBot3 (ROS 2)

A single-file ROS 2 node, `nleso_ntsmc_tracker.py`, that makes a TurtleBot3 Burger follow a circle (or a figure-8). It implements the composite controller from

> Wang, Zuo, Wang, Yang, *"Composite control for trajectory tracking of wheeled mobile robots with NLESO and NTSMC"*, IET Control Theory & Applications 15:1686–1694 (2021).

The file also adds the fixes needed to run that controller on a real robot. The same file runs without ROS as a self-test and as a simulated live monitor.

![Live monitor after a push test](tracking_run.png)

*Live monitor (`push_test2.csv`). Blue: the robot under the paper controller. Green: recovery mode. Purple line: a push of 8 cm that SLAM detected.*

---

## Quick start

| What | Command | Needs |
|---|---|---|
| Check the corrected formulas | `python3 nleso_ntsmc_tracker.py --selftest` | Python 3 only |
| Simulated robot + live plot | `python3 nleso_ntsmc_tracker.py --sim` | Python 3, matplotlib |
| Real robot | `python3 nleso_ntsmc_tracker.py --ros-args -p turbulence:=false` | ROS 2 Humble, TurtleBot3, matplotlib |

### Self-test

Runs in a few seconds. It checks the corrected formulas against numerical integration. It also runs two closed-loop scenarios: the corrected and the printed paper formula after a 15 cm push, and odometry-only and SLAM-corrected pose after a 15 cm slip that the wheels do not register. It prints `ALL PASSED` and exits with code 0.

### Simulation (no ROS)

```bash
python3 nleso_ntsmc_tracker.py --sim                       # 1.5 laps, random start, light turbulence 20-40 s
python3 nleso_ntsmc_tracker.py --sim --speed 0 --seed 7    # as fast as possible, repeatable
python3 nleso_ntsmc_tracker.py --sim --no-turbulence --on-path
python3 nleso_ntsmc_tracker.py --sim --wind 0.03 --wind-dir 90 --pose slam   # wind blower, SLAM pose
```

A unicycle model runs the same `TrackingPipeline` code as the ROS node. The sim tracks two poses: the true pose, and the pose the controller is given (`--pose`). This shows what odometry can and cannot see. The sim writes `tracking_sim_log.csv` and saves `tracking_sim.png` when you close the plot window.

| Option | Default | Meaning |
|---|---|---|
| `--speed` | `1` | Times faster than real time. `0` = as fast as possible. |
| `--seed` | `-1` | `-1` = a new random start and new turbulence each run. |
| `--no-turbulence` | off | Turns off the velocity turbulence. |
| `--on-path` | off | Starts exactly on the circle (the paper's set-up). |
| `--start-min` / `--start-max` | `0.05` / `0.15` | Random start distance from the circle (m). `--start-dist X` sets both. |
| `--turb-lin` / `--turb-ang` | `0.02` / `0.10` | Turbulence std. dev. (m/s, rad/s). |
| `--recovery-enter` | `0.05` | Error (m) above which recovery mode takes over. |
| `--wind` | `0` (off) | Wind blower drift speed (m/s). The wheels and odometry do not see it. |
| `--wind-dir`, `--wind-gust`, `--wind-yaw` | `90`, `0.5`, `0.05` | Direction the wind blows towards (deg, world frame), gust ratio, side-wind yaw. |
| `--wind-start`, `--wind-duration` | `20`, `20` | Wind time window (s). |
| `--pose` | `odom` | Pose the controller sees: `odom`, `slam` (simulated 5 Hz, 0.2 s late, 1 cm noise) or `true`. |
| `--log` | `tracking_sim_log.csv` | CSV output. |

### Real robot (ROS 2 Humble)

```bash
# on the robot
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_bringup robot.launch.py

# on the PC
source /opt/ros/humble/setup.bash
python3 nleso_ntsmc_tracker.py --ros-args -p turbulence:=false -p start:=on_path
```

- The path is placed around the robot's pose when the first `/odom` message arrives, so you do not need to reset odometry. Leave about 2·radius + 1 m of free space (2.6 m for the default 0.8 m radius).
- A matplotlib window shows the run live. When you close it, the plot is saved to `tracking_run.png`. Close it before you start the next run.
- After the run, the node sends a stop command for 1 s and then stops publishing, so it does not fight the next run on `/cmd_vel`.
- With `pose_source:=slam`, a SLAM or localisation node must publish `map → odom` on TF (slam_toolbox, Cartographer or AMCL). The node publishes zero velocity until that transform arrives.
- **Subscribes:** `/odom` (`nav_msgs/Odometry`), TF `map → odom` when `pose_source:=slam`.
- **Publishes:** `/cmd_vel` (`geometry_msgs/Twist`). On Jazzy, TB3 needs `TwistStamped`, so change the publisher type there.

### Manual wind test (wind blower on the real robot)

A wind blower, held by hand, blows on the robot during the run. The code has no setting for it. The test only works if the controller can see the drift:

```bash
python3 nleso_ntsmc_tracker.py --ros-args -p turbulence:=false -p pose_source:=slam
```

- **Use `pose_source:=slam`.** The wind slides the robot over the floor without turning the wheels, so wheel odometry does not register it. With `odom`, the controller thinks it is still on the path and does not correct. The self-test shows the difference for a 15 cm slide: with odometry only the 15 cm error stays, with SLAM it drops to 1.2 cm.
- **Turn the software turbulence off** (`turbulence:=false`) so the wind blower is the only disturbance.
- When SLAM puts the robot more than 8 cm from where odometry says, the node logs `DISPLACEMENT DETECTED ... (push, fan, slip)` (the code's wording) and draws a purple line on the live plot.
- **The CSV does not record the wind blower.** `wind_vx` and `wind_vy` are `nan` in robot logs, and `disturbance_v` / `disturbance_w` hold only the software turbulence. Note the blower's on/off times, direction and distance yourself.
- To rehearse in simulation, run `python3 nleso_ntsmc_tracker.py --sim --no-turbulence --wind 0.03 --wind-dir 90 --pose slam`. The `Wind` model there is a wind blower: it adds 3 cm/s of drift with ±50 % gusts, and ramps on and off over 1 s.

---

## Architecture

### System: robot, PC and ROS topics

```
┌─ TurtleBot3 Burger ──────────┐               ┌─ PC (ROS 2 Humble, over Wi-Fi) ────────┐
│                              │               │                                        │
│ LiDAR ───────────────────────┼──── /scan ───►│ SLAM / localisation node               │
│                              │               │ (slam_toolbox, Cartographer or AMCL)   │
│                              │               │   │ TF map → odom        /map ─► RViz  │
│                              │               │   ▼                                    │
│ OpenCR + wheel encoders ─────┼──── /odom ───►│ nleso_ntsmc_tracker.py  (50 Hz)        │
│                              │               │   │                                    │
│ wheel motors ◄───────────────┼─── /cmd_vel ──┼───┤                                    │
│                              │               │   ├─► live plot ─► tracking_run.png    │
│                              │               │   └─► CSV log   ─► tracking_log.csv    │
│                              │               │                                        │
└──────────────────────────────┘               └────────────────────────────────────────┘
      ▲                ▲
  wind blower     manual push        by hand, on the robot: they slide it without
                                     turning the wheels, so /odom cannot see them
```

- The robot runs `turtlebot3_bringup`. It publishes wheel odometry on `/odom` and the LiDAR scan on `/scan`, and it drives the wheels from `/cmd_vel`.
- The PC runs the tracker. With `pose_source:=slam`, it also runs a SLAM or localisation node that matches `/scan` to the map and publishes the correction `map → odom` on TF. RViz shows the map (`rviz_screenshot_*.png`).
- The robot and the PC talk over Wi-Fi. Odometry arrives late and commands take effect late, 0.2–0.4 s in total. The tracker compensates with `delay_comp`.

### Inside the tracker node: one control step (every 20 ms)

```
 /odom ─► odom_cb ─► pose_odom, measured (v, ω)
                         │
                         ▼
 1. pose        pose_source=odom:  pose = pose_odom
                pose_source=slam:  pose = MapOdomCorrection.apply(pose_odom)
                                   (waits for TF map → odom; smoothed and speed-limited;
                                    marks a jump > 8 cm as a push / wind blower)
                         │
 2. first step only:  TrackingPipeline is built and the path is placed around the robot (LocalFrame)
                         │
                         ▼
 3. TrackingPipeline.command(t, pose)
      DelayCompensator.predict()   where the robot will be after delay_comp (0.3 s)
      LocalFrame.to_local()        into the path frame (circle centre = origin)
      CompositeTracker.step()      paper controller or recovery, reference taken at t + delay
                         │ (v, ω)
                         ▼
 4. Turbulence.velocity()          adds the test disturbance (turbulence:=true, 15–45 s)
                         │ (v + Δv, ω + Δω)
                         ▼
 5. publish /cmd_vel,  write a CSV row,  add to History (live plot)
 6. after laps × lap time: send stop for 1 s, then stop publishing
```

ROS runs in a background thread (the `/odom` callback and the 50 Hz timer). The matplotlib window runs in the main thread and refreshes 10 times per second. A thread-safe `History` object passes data between them.

### Controller

`CompositeTracker` switches between two controllers. Both outputs pass through the same wheel limits:

```
                    position error > recovery_enter (5 cm)
 ┌────────────────────┐ ─────────────────────────────────► ┌────────────────────────┐
 │ paper              │                                    │ recovery               │
 │ NlesoNtsmc         │ ◄───────────────────────────────── │ RecoveryTracker        │
 │ (NLESO + NTSMC)    │   error < recovery_exit (2 cm)     │ (Kanayama + drive to   │
 │ learns k_turn      │   and heading error < 0.3 rad      │  the target point)     │
 └─────────┬──────────┘                                    └───────────┬────────────┘
           └──────────────────────► shape_command ◄────────────────────┘
                                   (wheel limits, rate limits)
                                           │
                                           ▼
                                         (v, ω)
```

- **Paper mode** learns the turning gain `k_turn` (actual ÷ commanded turn rate) from NLESO 1. It learns only while settled on the path, slowly, and within 0.75–1.35.
- **Recovery mode** steers by the position error, so it can return from large offsets. It blends Kanayama path following (below 0.2 m) with driving straight at the target point (above 0.6 m), and divides ω by `k_turn`.
- **Back to paper mode:** the observers restart from the current errors. v and ω continue without a jump, and `f1_hat` starts from the learned `k_turn`.

Inside `NlesoNtsmc` (the paper controller):

```
 robot pose (X, Y, θ)                           reference at t + delay
 in the path frame                              (Xr, Yr and derivatives)
           │                                               │
           ▼                                               ▼
 chained transform (eqs. 9–13)                  reference chained system (eqs. 14–16)
 z2 = X cos θ + Y sin θ                         zr1 = θr,  zr3,  ωr
 z3 = X sin θ − Y cos θ                                    │
           └───────────────────────┬───────────────────────┘
                                   ▼
             tracking errors (eq. 17):  e1 = θ − zr1,   e3 = z3 − zr3
                    ┌──────────────┴───────────────┐
                    ▼                              ▼
          NLESO 1 (eqs. 25–26)            NLESO 2 (eqs. 28–30)
          estimates e1_hat, f1_hat        estimates e3_hat, e4_hat (= de3/dt), f2_hat
                    │                              │
                    ▼                              ▼
          Controller 1 (eq. 27)           Controller 2, NTSMC (eq. 31)
          v1* = −k1·sign(e1)|e1|^α        s   = e3 + e4_hat^(p/q) / β
                − f1_hat                  v2* = −(β·q/p·e4_hat^(2−p/q) + k2·s
          ω   = v1* + ωr                          + (D+η)·sat(s/bl)) − f2_hat
                    │                              │
                    └──────────────┬───────────────┘
                                   ▼
             v = z3·ω_eff + (v2* − z2·dω/dt) / ω_eff        [E1, corrected]
             ω_eff = ω + f1_hat  (the robot's actual turn rate; robot tuning only)
                                   │
                                   ▼
             v ≥ v_floor·vr  ─►  low-pass (0.1 s)  ─►  shape_command  ─►  (v, ω)
```

The observers are integrated in 10 substeps per control step. Each observer is fed the command that was actually applied after the limits, so it stays consistent with what the robot did.

### Disturbances: where they act and what can see them

| Disturbance | How it is applied | Where it acts | Seen by `/odom`? | Seen by SLAM? | In the CSV? | In simulation |
|---|---|---|---|---|---|---|
| Software turbulence | `turbulence:=true` (default), 15–45 s | Added to `/cmd_vel` after the controller. The controller does not know about it. | Yes: the wheels execute it | Yes | `disturbance_v`, `disturbance_w` | `Turbulence` (same class) |
| Wind blower | By hand, on the real robot | Slides the robot over the floor | No | Yes | No. The live plot marks it if SLAM sees > 8 cm. | `Wind` (`--wind`) |
| Manual push | By hand | Moves the robot without turning the wheels | No | Yes | No. The live plot marks it if SLAM sees > 8 cm. | `slip_scenario` (`--selftest`) |
| Wi-Fi delay | The network (0.2–0.4 s in total) | Odometry and commands arrive late | – | – | No | Not modelled. `--sim` runs with `delay_comp` = 0. |

### Run modes

All three modes use the same controller classes. The sim and the ROS node both call `TrackingPipeline.command()`, so a change to the controller shows up in both.

| Mode | Entry point | Robot | Pose the controller sees | Disturbances | Output |
|---|---|---|---|---|---|
| `--selftest` | `selftest()` | Ideal unicycle | True pose, or simulated odometry / SLAM | 15 cm push, 15 cm slip | PASS/FAIL lines, exit code |
| `--sim` | `sim_main()` → `run_sim()` | Unicycle | `--pose odom`, `slam` or `true` | `Turbulence`, `Wind` | Live plot, `tracking_sim.png`, `tracking_sim_log.csv` |
| No flag | `main()` → `TrackerNode` | TurtleBot3 Burger | `/odom`, or `/odom` + TF `map → odom` | Turbulence, wind blower, pushes | Live plot, `tracking_run.png`, `tracking_log.csv` |

### Code layout (`nleso_ntsmc_tracker.py`, in file order)

| Part | Names | What it does | In the paper? |
|---|---|---|---|
| Helpers | `wrap`, `sgn`, `spow`, `phi` | Angle wrapping, sign-preserving power, the paper's segmented function φ(e). | φ: yes |
| Robot limits | `shape_command` | Keeps the turn and reduces v so that \|v\| + \|ω\|·0.08 ≤ 0.20 m/s (Burger wheel limit). Forward only. Rate limits on v and ω. | No |
| Errata formulas | `velocity_from_chained`, `velocity_printed_in_paper`, `sliding_time`, `e1_invariant_bound` | Corrected formulas E1, E7 and E6, plus the printed E1 for comparison. | Corrected |
| Reference paths | `CircleRef`, `FigureEightRef`, `LocalFrame`, `random_start`, `lap_circle` | Paths with their derivatives. The path frame is anchored at the robot's start pose. Random start off the path. | Circle: yes |
| Disturbance models | `Turbulence`, `Wind` | Random disturbance on the command (sim and robot). Wind blower drift (sim only). | No |
| Localisation | `compose`, `inverse`, `MapOdomCorrection` | pose_map = (map→odom) · pose_odom, low-pass filtered and speed-limited so SLAM jitter does not jerk the controller. Real pushes are still followed within a few seconds. | No |
| Delay | `DelayCompensator` | Integrates the commands of the last `delay_comp` s forward from the measured pose. | No |
| Logging | `CSV_HEADER`, `csv_row` | CSV columns. | – |
| Controllers | `RecoveryTracker` | Kanayama + drive to the target point. | No |
| | `NlesoNtsmc` | Paper controller with `ROBOT_TUNING` and `PAPER_TUNING`. | Yes, with the E1 fix |
| | `CompositeTracker` | Switches between paper and recovery mode, learns `k_turn`. | No |
| | `TrackingPipeline` | Delay prediction → path frame → controller. Shared by the ROS node and the sims. | – |
| Live monitor | `History`, `lap_summary`, `run_live_plot` | Thread-safe plot data, end-of-run summary, matplotlib window. | – |
| ROS 2 node | `main()` → `TrackerNode` | Parameters, `odom_cb`, `update_slam` (TF, push detection), 50 Hz `loop`. | – |
| Offline | `run_sim`, `sim_main`, `slip_scenario`, `selftest` | Simulation and self-test. | – |
| Command line | `if __name__ == "__main__"` | `--selftest`, `--sim`, otherwise the ROS node. | – |

### From the paper to the robot

Each part that is not in the paper was added to fix a problem seen in simulation or in a recorded run:

1. **Paper controller.** `NlesoNtsmc` with the Table 1 gains. The printed v formula turned out to be wrong [E1]: with it, the robot does not return after a push. The formula was corrected, and `--selftest` checks it.
2. **Robot tuning.** Slower observers, a boundary layer instead of `sign()`, and an output filter. These were tuned in simulation with 0.1 s delay, motor lag and odometry noise.
3. **Wheel limits** (`baseline_random.csv`, `real_wind_map.csv`). Wheel saturation made the robot turn at about 40 % of the commanded rate, so it drove wide loops. A step from −0.16 to +0.22 m/s made the wheels slip. The fix is `shape_command`.
4. **Braking near the path** (`baseline_fixed.csv`). The robot stopped, the target ran ahead, and recovery took over every ~0.5 s. The fix is `v_floor`.
5. **Slow along-track correction** (`run_odom.csv`). The fix is k1 = 1.0, plus ω = 0.15 instead of 0.105 for faster settling (`run_omega015.csv`).
6. **Large offsets.** After a sideways push, the paper controller drives a long chord: a 15 cm push grows to ~50 cm and takes ~15 s to recover. Recovery mode from 5 cm brings the robot back in ~5 s.
7. **Turning gain.** The robot does not turn exactly as commanded, so `k_turn` is learned. When it was learned freely under turbulence it fell to 0.56, so it is now slow, bounded and frozen off the path.
8. **Wi-Fi delay** (0.2–0.4 s). The controller corrected errors that were already gone, overshot and reversed (V shapes). The fix is `DelayCompensator`.
9. **What odometry cannot see** (push, wind blower, slip). The fix is `pose_source:=slam` with `MapOdomCorrection`.
10. **SLAM jitter** (`real_wind_map.csv`: 3–7 cm steps every 0.2 s). The correction is now applied smoothly and speed-limited, and the node warns when SLAM and odometry differ by more than 15 cm.
11. **Tests.** Software turbulence (`run*.csv`), manual pushes (`push_test*.csv`) and the wind blower (`real_wind_map.csv`).

### Corrections to the paper (errata)

The code fixes these errors in the paper. The docstring refers to a separate write-up, `errata_Wang2021_NLESO_NTSMC.pdf`, which is not in this folder.

| Ref. | Paper prints | Corrected | Effect |
|---|---|---|---|
| **E1** | v = z3·ω + v2\* − z2·ω̇ | v = z3·ω + (v2\* − z2·ω̇) / ω | **The only error that changes the motion.** With the printed formula the robot does not return after a push (the self-test shows a 422 cm error vs 0.16 cm). \|ω\| is held ≥ 0.05 to avoid division by zero. |
| E2 | sign of f2 | f2 = −(zr2·vr1)′ + f2\* | None. NLESO 2 estimates f2. |
| E6 | \|e1\| ≥ (M1/k12)^α | \|e1\| ≥ (M1/k12)^(1/α) | `e1_invariant_bound()` |
| E7 | t_s with β | t_s = p / (β^(q/p)(p−q)) · \|e3(t_r)\|^(1−q/p) | `sliding_time()` |
| E3–E5 | – | – | Proof and labels only. Nothing to implement. |

`-p printed_v_formula:=true` runs the printed (wrong) formula for comparison. Be ready to stop the robot.

### Tunings

`paper_gains:=true` uses the paper's Table 1 values unchanged: pure `sign()` and no output filter. It also turns off wheel shaping, so v can go negative. The default robot tuning keeps the controller gains but changes the following:

| Parameter | Paper | Robot | Why |
|---|---|---|---|
| `xi01`, `xi02` | 0.1, 0.1 | 0.2, 0.5 | Slower observers that tolerate delay and odometry noise. |
| `boundary_layer` | 0 (`sign`) | 0.1 | Prevents chattering. |
| `v_filter_tau` | 0 | 0.1 s | Wheels cannot follow step-to-step jumps. |
| `use_w_estimate` | off | on | Uses ω_cmd + f̂1 (actual turn rate) in the v conversion. |
| `k1` | 0.1 | 1.0 | A 2 cm along-track gap took > 15 s to close with 0.1 (`run_odom.csv`). |
| `v_floor` | 0 | 0.5 × ref. speed | The controller braked to v = 0 near the path and recovery kept taking over (`baseline_fixed.csv`). |
| `v_min`, `wheel_max`, `acc_v`, `acc_w` | – | 0, 0.20 m/s, 0.5 m/s², 3.0 rad/s² | Wheel saturation caused wide loops. A −0.16 → +0.22 m/s step made the wheels slip (`baseline_random.csv`). |

Table 1 gains (both tunings): a01 = 1.0, a02 = 0.25, R1 = 1.0, α = 0.9, b01 = 1.5, b02 = 0.75, b03 = 0.125, R2 = 4.0, k2 = 3.5, β = 5.0, D = 0.1, η = 0.01, p = 103, q = 101.

---

## ROS parameters

Set them with `--ros-args -p name:=value`.

| Parameter | Default | Meaning |
|---|---|---|
| `rate` | `50.0` | Control rate (Hz). |
| `path` | `circle` | `circle` or `eight` (figure-8: amplitude = `radius`, frequency = 0.75 × `omega`). |
| `radius` | `0.8` | Circle radius (m). |
| `omega` | `0.15` | Angular speed on the circle (rad/s). 0.12 m/s at r = 0.8. |
| `laps` | `1.5` | Run length in laps (1.5 laps = 63 s at ω = 0.15). |
| `start` | `random` | `random` = the robot starts off the circle and the reference starts at the nearest point. `on_path` = the robot starts on the circle. |
| `start_min` / `start_max` | `0.05` / `0.15` | Random start distance from the circle (m). |
| `seed` | `-1` | Random start and turbulence seed. `-1` = new each run. The log prints the seed so you can repeat a run. |
| `paper_gains` | `false` | Use the paper's Table 1 tuning unchanged. |
| `printed_v_formula` | `false` | Use the paper's wrong v formula [E1]. |
| `v_floor` | `0.5` | Minimum v as a fraction of the reference speed (0 = off). |
| `recovery` | `true` | Use the recovery controller when far off the path. |
| `recovery_enter` / `recovery_exit` | `0.05` / `0.02` | Switching thresholds (m). |
| `delay_comp` | `0.3` | Delay to predict over (s). 0 = off. |
| `pose_source` | `odom` | `odom` = wheel odometry only. `slam` = odometry corrected by TF `map → odom`. |
| `map_frame` / `odom_frame` | `map` / `""` | `""` = take the odom frame from the `/odom` header. |
| `slam_timeout` | `2.0` | Seconds without a TF update before a warning. |
| `slam_smoothing`, `slam_max_lin`, `slam_max_ang` | `1.0`, `0.10`, `0.20` | Low-pass time constant (s) and speed limits (m/s, rad/s) on the SLAM correction. |
| `turbulence` | `true` | Add random turbulence to `/cmd_vel`. The controller does not know about it. |
| `turbulence_lin`, `turbulence_ang`, `turbulence_tau` | `1.00`, `1.50`, `0.20` | Turbulence std. dev. (m/s, rad/s) and correlation time (s). |
| `turbulence_start`, `turbulence_duration` | `15.0`, `30.0` | Turbulence time window (s). |
| `plot` | `true` | Show the live matplotlib monitor. |
| `log_file` | `tracking_log.csv` | CSV output. It is overwritten on every run. |

---

## CSV log format

The ROS node and the sim write the same columns, one row per control step:

| Columns | Meaning |
|---|---|
| `time` | Seconds since the start of the run. |
| `x`, `y`, `theta` | Robot pose. Sim: the true pose. Robot: the pose the controller used. |
| `xr`, `yr`, `position_error` | Target point now, and the distance to it (m). |
| `path_error` | Distance to the circle itself, not to the moving target (m). Only in newer logs. |
| `v_cmd`, `w_cmd` | Controller output. |
| `v_applied`, `w_applied` | Output plus turbulence (what was sent to `/cmd_vel`). |
| `v_measured`, `w_measured` | Velocity from `/odom`. |
| `disturbance_v`, `disturbance_w` | Software turbulence added. The real wind blower or a push is not recorded here. |
| `e1`, `e3`, `f1_hat`, `f2_hat`, `sliding_surface` | Paper controller internals. `nan` in recovery mode. |
| `mode`, `k_turn` | `paper` or `recovery`, and the learned turning gain. |
| `x_meas`, `y_meas`, `theta_meas` | Pose the controller saw. Differs from `x, y, theta` only in the sim. |
| `wind_vx`, `wind_vy` | Sim wind drift. `nan` in robot logs: the real wind blower is not measured. |

## Recorded runs

All logs in this folder come from the ROS node. The statistics were computed from the files. "On path" means the paper controller first drives within 3 cm of the target.

| File | Length | Disturbance | Result / notes |
|---|---|---|---|
| `baseline_fixed.csv` | 60 s | none | On path after 7.9 s, then RMS 3.4 cm. The code cites this run for the paper controller stopping near the path (led to `v_floor`). |
| `baseline_floor.csv` | 60 s | none | On path after 35 s, then RMS 4.1 cm. 88 % of the time in recovery mode. |
| `baseline_random.csv` | 60 s | none | Max error 115 cm, v down to −0.22 m/s. Cited for wheel saturation loops and SLAM jumps (led to `shape_command`). |
| `real_wind_map.csv` | 60 s | manual wind (wind blower), SLAM pose, turbulence off | The logged pose moves sideways up to 22 cm within 1 s, more than in any other log. The code attributes much of this to localisation jumps (3–7 cm steps every 0.2 s), not to the wind blower. That led to the smoothed `MapOdomCorrection`. |
| `paper_only.csv` | 45 s | none | Paper controller only, no recovery mode. The error grew to 41.5 cm. |
| `run.csv`, `run_odom.csv`, `run_odom_tuned.csv`, `run_omega015.csv` | 60–63 s | turbulence (\|Δv\| ≤ 0.2 m/s, \|Δω\| ≤ 1.1 rad/s) | RMS 2.6–3.4 cm once on the path. The pose came from odometry only (no sideways motion in the log), so these runs cannot show wind or pushes. `run_odom.csv` motivated k1 = 1.0, and `run_omega015.csv` motivated ω = 0.15. |
| `push_test.csv` | 84 s | manual pushes | Max error 57 cm. |
| `push_test2.csv` | 84 s | manual pushes | On path after 6.1 s, then RMS 5.0 cm, max 11.9 cm. Shown in `tracking_run.png`. |
| `tracking_log.csv` | 3 s | – | Default log name, overwritten by every run. It holds a run that stopped after 3 s. |

Other files: `rviz_screenshot_*.png` is the SLAM map of the test area. `__pycache__/` can be deleted.

---

## Things to know

- **Turbulence is on by default in the ROS node, and it is strong.** The defaults are 1.00 m/s and 1.50 rad/s std. dev. from 15 s to 45 s. That is more than the robot's top speed and much more than the recorded `run*.csv` logs used. Pass `-p turbulence:=false` for clean runs, or set `turbulence_lin` / `turbulence_ang` explicitly.
- **The default `pose_source` is `odom`**, although the module docstring says `slam`. With odometry only, pushes, slip and wind are not seen and not corrected (the self-test shows a 15 cm offset that stays). Use `-p pose_source:=slam` with a SLAM node running.
- The docstring describes the random start as 0.2–0.5 m off the circle. The actual defaults are 0.05–0.15 m (`start_min`, `start_max`).
- No controller can track better than its localisation. The node warns when SLAM and odometry disagree by more than 15 cm with no push or wind. With `pose_source:=slam`, it marks a displacement greater than 8 cm on the plot (a push, the wind blower, or slip).
- The node warns when `k_turn` leaves 0.8–1.25 (the robot turns differently from what was commanded). Check that `TURTLEBOT3_MODEL=burger` on the robot.
