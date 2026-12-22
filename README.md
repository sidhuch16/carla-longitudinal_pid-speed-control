# PID Speed Control in CARLA — Staged Experiment

I built this project to learn how a vehicle responds to a PID speed controller, not just how to write the PID equation. Using **CARLA 0.9.16** and a simulated **Tesla Model 3**, I tested how quickly the car responds to changing speed targets, how much it overshoots, and how accurately it holds a speed after the initial acceleration.

This is a **PID-only longitudinal control** experiment. The controller manages throttle and braking; steering is fixed at `0.0`. It does **not** include feedforward, lane keeping, obstacle detection, or autonomous route planning.

![Target speed and actual speed from the completed experiment](docs/assets/staged_speed_response_verified.png)

*The graph is based on my recorded CARLA run, not an idealized response.*

## The experiment

I used the same controller throughout a 27-second drive, changing only the target speed according to this schedule:

| Time | Target speed | Purpose |
| --- | --- | --- |
| 0–6 s | 10 km/h | Accelerate from rest and approach a low speed |
| 6–12 s | 20 km/h | Respond to the first speed increase |
| 12–18 s | 30 km/h | Test another speed increase |
| 18–21 s | Ramp from 30 to 15 km/h | Follow a gradually decreasing target |
| 21–27 s | 15 km/h | Settle and maintain a steady speed |

The vehicle is controlled every **0.05 seconds (20 Hz)**. Before collecting data, the script gives CARLA one second to settle the vehicle's physics. It measures **horizontal speed** so that vertical motion during spawning doesn't appear as forward driving speed.

### Controller settings

| Parameter | Value |
| --- | ---: |
| Proportional gain, `Kp` | 0.20 |
| Integral gain, `Ki` | 0.03 |
| Derivative gain, `Kd` | 0.01 |
| Derivative low-pass filter | 0.30 s |
| Integral limit | ±50 |
| Simulation step | 0.05 s |
| Total experiment | 27 s |

The controller calculates the error between the target and measured speed. **P** reacts to the current error, **I** gradually corrects error that remains over time, and **D** responds to changes in measured speed. I used derivative-on-measurement with filtering to limit spikes and noise, plus conditional integration to reduce integral windup.

The signed PID output is converted into a throttle command when positive and a brake command when negative. Both commands are limited to CARLA's 0–1 range.

For more detail, see [PID concepts and implementation](docs/PID_EXPLAINED.md).

## Measured results

The latest staged run completed **540 out of 540 control samples** with **no reported collisions**. The results below come from `examples/staged_verified_log.csv` and `examples/staged_verified_metrics.csv`.

| Stage | MAE (km/h) | RMSE (km/h) | IAE (km/h·s) | Rise time (s) | Overshoot | Settling time (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 → 10 km/h | 1.376 | 2.955 | 8.259 | 0.177 | 3.18% | Not reached |
| 10 → 20 km/h | 1.384 | 2.447 | 8.307 | 0.968 | 0% | Not reached |
| 20 → 30 km/h | 1.119 | 2.467 | 6.717 | 0.369 | 0.96% | 2.10 |
| Ramp 30 → 15 km/h | 0.804 | 0.862 | 2.413 | — | — | — |
| Hold at 15 km/h | 0.144 | 0.223 | 0.863 | — | — | 0.30 |

**Overall performance across all 27 seconds:**

| Metric | Measured value |
| --- | ---: |
| Mean absolute error (MAE) | **0.984 km/h** |
| Root mean squared error (RMSE) | **2.172 km/h** |
| Integrated absolute error (IAE) | **26.559 km/h·s** |
| Integrated squared error (ISE) | **127.349 (km/h)²·s** |
| Final measured speed | **15.063 km/h** |
| Final speed error (target − actual) | **−0.063 km/h** |

*Rise time is measured between 10% and 90% of each upward speed step, not from the instant the new target is commanded. Overshoot is a percentage of the requested step size. Settling means the speed entered and stayed within ±2% of the target until the end of the observed stage. Step-response rise time and overshoot are not reported for the ramp or final hold.*

![Mean absolute tracking error in each stage](docs/assets/staged_stage_mae_verified.png)

## What I learned from the results

**Fast acceleration doesn't necessarily mean fast settling.** The car responded to the 10 and 20 km/h commands, but it hadn't stayed within the ±2% settling band by the time the next stage started. The remaining error was small, yet the integral term was still correcting it. This helped me understand why rise time and settling time should be measured separately.

**The 30 km/h step had the clearest response.** The maximum recorded speed was **30.101 km/h**, about **0.96% overshoot** relative to the approximately 10.49 km/h step. It settled within the ±2% band after **2.10 seconds**.

**The ramp reduced the need for strong braking in this run.** During the three-second decrease from 30 to 15 km/h, the largest brake command was **0.0225** (2.25% of the available command range). The mean absolute tracking error was **0.804 km/h**. That describes how the controller behaved, but brake percentage alone does not prove passenger comfort; acceleration and jerk would need to be measured separately.

**The final 15 km/h hold was the most accurate part of the test.** Its MAE was **0.144 km/h**, and it settled within ±2% after **0.30 seconds**. The last speed reading was **15.063 km/h**. This is a finite-run result, not a claim that theoretical steady-state error is exactly zero.

### Comparison with my earlier run

| Metric | Earlier staged run | Latest staged run |
| --- | ---: | ---: |
| Overall MAE (km/h) | 0.967 | 0.984 |
| Overall RMSE (km/h) | 2.063 | 2.172 |
| Overall IAE (km/h·s) | 26.118 | 26.559 |
| Settling time at 30 km/h | 2.20 s | 2.10 s |
| MAE during final 15 km/h hold | 0.200 km/h | 0.144 km/h |

The latest run held 15 km/h more closely, although its overall error was slightly higher. **This is not a controlled gain-tuning comparison:** the earlier code used 3-D speed and did not have the same startup settling procedure. I kept the earlier data for reference, but I would repeat the updated experiment under identical conditions before calling either run better.

The full interpretation is in [Staged performance notes](docs/STAGED_PERFORMANCE.md).

## Run the project

Start **CARLA 0.9.16** and make sure its Python API is available in your environment. The script connects to the simulator at `localhost:2000`.

From the project folder, run:

```powershell
python .\pid_speed_control.py
```

The script runs **only the 27-second staged profile**. After the drive it writes:

```text
results/staged_log.csv       # One row per simulation step
results/staged_metrics.csv   # Performance summary for each stage
```

To calculate metrics again from an existing log without starting CARLA:

```powershell
python .\performance_metrics.py .\results\staged_log.csv
```

To reproduce the measurements shown in this README:

```powershell
python .\performance_metrics.py .\examples\staged_verified_log.csv
```

The `results/` files are replaced on each new run, so I save a copy of any experiment I want to keep.

## Repository contents

| File or folder | What it contains |
| --- | --- |
| `pid_speed_control.py` | PID-only CARLA staged experiment |
| `performance_metrics.py` | Calculations for rise time, overshoot, settling, MAE, RMSE, IAE, ISE and control effort |
| `docs/PID_EXPLAINED.md` | Explanation of the PID terms and filtering |
| `docs/STAGED_PERFORMANCE.md` | Detailed observations from the recorded experiment |
| `docs/assets/` | Speed-response and performance charts |
| `examples/` | Recorded latest and historical experiments |
| `tests/` | Automated tests for the analysis code |

Run the analysis tests without starting CARLA:

```powershell
python -m unittest discover -s tests -v
```

## Limitations and next steps

This project only controls **longitudinal speed**. With steering fixed at zero, staying on the road during one run does not mean the vehicle can keep itself centered in a lane. The controller also cannot detect obstacles or make driving decisions.

My next step is to repeat the staged test several times under the same conditions and compare the results. After that, I want to measure acceleration and jerk, then experiment with changing one PID gain at a time. Lane-following control will be a separate project once I have a more reliable longitudinal baseline.
