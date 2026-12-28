# ROS 2 Flight Recorder for a Balancing Rod

[![tests](https://github.com/57baek/pendulum-ros2-flight-recorder/actions/workflows/tests.yml/badge.svg)](https://github.com/57baek/pendulum-ros2-flight-recorder/actions/workflows/tests.yml)

A robot fell over. The log is all you have. What went wrong?

This project balances a MuJoCo rod through ROS 2, damages the sensor line on purpose (late, noisy or lost readings), records everything with rosbag, and then finds the fault **from the log alone**.

## Results

### 1. How much delay before the rod starts shaking?

![Swing against sensor delay for PD and LQR](docs/figures/delay_sweep.png)

| Controller | Predicted limit | Last quiet run | First shaking run | First fall |
|---|---|---|---|---|
| PD | 157.6 ms | 155 ms | 160 ms | none up to 200 ms |
| LQR | 57.8 ms | 55 ms | 60 ms | 170 ms |

The limit was calculated before flying, and both controllers start shaking within one 5 ms step of it.

**LQR reacts faster, but it tolerates only about a third of the delay.** Its gains are three to four times higher, so it acts harder on old information. The theory predicts where shaking *starts*, not where the rod falls: LQR shakes from 60 ms but only falls at 170 ms.

### 2. Can the fault be found from the log alone?

![Fault sizes from the log against the true sizes](docs/figures/blind_test.png)

40 flights with random faults. Delay, noise and lost readings are each switched on with a 50% chance, so a flight can have all three or none.

| | Found | False alarms |
|---|---|---|
| Delay | 22 of 26 | 0 of 14 |
| Extra noise | 17 of 17 | 0 of 23 |
| Lost readings | 16 of 16 | 0 of 24 |
| **All faults named exactly** | **36 of 40** | |

- When a delay was found, the median error was 0 ms and the worst was 10 ms.
- The 4 misses were delays of 10 to 45 ms on the PD controller, far below its 158 ms limit. The rod stayed steady, so the log held little evidence.
- Every flight that shook or fell had a delay past the predicted limit. Noise and lost readings alone never did it here.

## How it works

```mermaid
flowchart LR
    sim[sim_node<br/>MuJoCo rod] -- /joint_states --> fault[fault_node<br/>delay, noise, loss]
    fault -- /joint_states_faulty --> control[controller_node<br/>PD or LQR]
    control -- /torque_cmd --> sim
    fault -.-> bag[(rosbag)]
    control -.-> bag
    bag --> diagnose[diagnose.py]
```

**Lockstep.** The rod waits for each torque before it moves. A 160 ms delay is therefore exactly 32 control steps on any computer. A recorded ROS flight equals the same loop in plain Python, number for number (`tests/test_ros.py`).

**What the diagnosis may see.** Only the readings the controller received and the torques it sent. Not the fault settings, not the true motion, not which controller was flying. Message stamps show the arrival time, so they do not reveal the delay.

| Question | How it is answered |
|---|---|
| Lost readings? | A lost reading leaves an exact copy of the one before. Count the copies. |
| Delay? | Change in angular momentum must equal the sum of torque times time. Late readings only agree with *older* torques. Try every delay from 0 to 225 ms and keep the best fit. |
| Noise? | The mismatch that is left at the best delay. |
| Is the delay the reason? | Fit kp and kd from the log, calculate the delay limit for those gains, and compare. |

**The delay limit.** For a small tilt on one hinge, with readings that arrive $T$ seconds late:

$$I_p s^2 + b s - U_0 + (k_p + k_d s)\thinspace e^{-sT} = 0$$

Shaking starts when $s = j\omega$, which gives

$$(I_p \omega^2 + U_0)^2 + (b\omega)^2 = k_p^2 + (k_d \omega)^2, \qquad
T = \frac{1}{\omega}\left[\arctan\frac{k_d \omega}{k_p} + \arctan\frac{b\omega}{I_p \omega^2 + U_0}\right]$$

Each torque is held for 5 ms, which already acts like 2.5 ms of delay, so 2.5 ms is subtracted.

## Run it

Needs [pixi](https://pixi.sh). It installs ROS 2 Jazzy and everything else inside this folder.

```bash
git clone https://github.com/57baek/pendulum-ros2-flight-recorder.git
cd pendulum-ros2-flight-recorder

pixi run test                                                        # 16 tests, one is a real ROS flight
pixi run fly controller:=lqr delay_steps:=36 bag:=results/my_run     # 36 steps = 180 ms
pixi run analyze results/my_run
```

```
outcome      fell
faults       readings arrive 180 ms late
controller   kp = 35.30 N*m/rad, kd = 7.68 N*m*s/rad (fitted)
delay limit  58 ms for these gains
verdict      the delay is PAST the limit: this alone makes the rod shake
```

`pixi run sweep` and `pixi run blind` record all flights again and redraw the figures (about 5 minutes each).

## Limits

- **Simulation only.** The faults are simple and the recorder never fails.
- **The diagnosis knows the rod well.** With a 10% error in the rod's mass, delay detection hardly changes (21 to 22 of 26), but the leftover mismatch looks like noise: 8 false noise alarms in 23 flights, and only 27 to 28 of 40 flights fully right.
- **Healthy sensor noise is assumed known** (0.001 rad, from a data sheet).
- **Lockstep hides real timing problems.** On a robot the delay changes from message to message. Here it is constant.
- The thresholds were chosen on 200 practice flights with other random seeds, before the 40 test flights were recorded.

## Files

| Path | Content |
|---|---|
| `flight_recorder/` | nodes, faults, diagnosis, delay theory |
| `launch/flight.launch.py` | starts one flight, with or without recording |
| `scripts/` | delay sweep, blind test, analysis of one log |
| `tests/` | 16 tests |

The rod model and the controllers come from [inverted-pendulum-model](https://github.com/57baek/inverted-pendulum-model), where they are derived and checked.
