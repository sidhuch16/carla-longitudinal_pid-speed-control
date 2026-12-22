# What My Latest Staged PID Experiment Showed

This is a record of my **PID-only longitudinal speed-control test in CARLA 0.9.16**. I kept the results as they came out, including the parts that didn't meet my settling-time target. The point is to understand what my controller does, not just make a graph that looks good.

The latest run is saved in `examples/staged_verified_log.csv` (all 540 measurements) and `examples/staged_verified_metrics.csv` (calculated performance). I also kept my earlier experiment as `staged_legacy_log.csv` and `staged_legacy_metrics.csv` so I can compare what I learned.

## The experiment

I drove a simulated Tesla Model 3 using **throttle and brake only**. There was no feedforward, automatic steering, lane keeping, or obstacle avoidance. The car's steering command stayed at zero.

| Setting | Value |
| --- | --- |
| PID gains | Kp 0.20, Ki 0.03, Kd 0.01 |
| Derivative filter | 0.30 s |
| Integral limit | ±50 |
| Update interval | 0.05 s (20 Hz) |
| Startup | 1-second physics warmup before measurement |
| Speed measurement | Horizontal speed magnitude |
| Driving duration | 27 simulated seconds |
| Data points | 540 |
| Collisions reported | None |

The target followed this sequence: **10 km/h for 6 seconds → 20 km/h for 6 seconds → 30 km/h for 6 seconds → gradual slowdown to 15 km/h over 3 seconds → hold 15 km/h for 6 seconds**.

![Measured speed and target speed](assets/staged_speed_response_verified.png)

## Results from the new CSV

| Stage | MAE (km/h) | RMSE (km/h) | IAE (km/h·s) | Rise time (s) | Overshoot (% of step) | Settling (s) | Peak brake (0–1) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 → 10 | 1.376 | 2.955 | 8.259 | 0.177 | 3.18 | Not observed | 0.224 |
| 10 → 20 | 1.384 | 2.447 | 8.307 | 0.968 | 0.00 | Not observed | 0.000 |
| 20 → 30 | 1.119 | 2.467 | 6.717 | 0.369 | 0.96 | 2.10 | 0.000 |
| 30 → 15 ramp | 0.804 | 0.862 | 2.413 | N/A | N/A | N/A | 0.0225 |
| Hold 15 | 0.144 | 0.223 | 0.863 | N/A | N/A | 0.30 | 0.000 |

Across all **27 seconds**: **MAE 0.984 km/h**, **RMSE 2.172 km/h**, **IAE 26.559 km/h·s**, **ISE 127.349 (km/h)²·s**. The vehicle's final logged speed was **15.063 km/h** at 26.95 seconds.

![Mean absolute tracking error by stage](assets/staged_stage_mae_verified.png)

## What I noticed

### Starting from rest (0–6 s)

The car initially needed full throttle, then briefly reached **10.318 km/h** while trying to hold 10 km/h. That is **3.18% overshoot** relative to the 10 km/h step. Its largest brake command in this stage was **0.224**, about 22.4% of the normalized brake range.

The measured 10–90% rise time was **0.177 seconds**. I need to interpret that carefully: rise time measures the interval between two speed thresholds, **not the total time from pressing the throttle to reaching the target**. The run includes roughly 0.4 seconds before the car visibly began moving forward. The controller still hadn't settled inside the ±2% band by 6 seconds.

### 10 to 20 km/h (6–12 s)

This stage reached 90% of the commanded speed increase quickly, with a **0.968-second rise time**, but the last speed before the next command was **19.505 km/h**, still about **0.495 km/h below the target**. It didn't meet our settling test within this six-second stage.

That helped me see how integral action keeps adjusting even after the big acceleration is over.

### 20 to 30 km/h (12–18 s)

This was the clearest step response. The car peaked at **30.101 km/h**, or **0.96% overshoot relative to the approximately 10.49 km/h step**, and met the ±2% settling requirement **2.10 seconds** after the command. The last speed before the ramp was **29.696 km/h**.

It's a useful reminder that rise time, overshoot, and settling time should be read together.

### Slowing down to 15 km/h (18–21 s)

Here, the target moved continuously from 30 to 15 km/h instead of changing in one step. The car's mean absolute tracking error was **0.804 km/h**, with a peak absolute error of **1.620 km/h**. The largest normalized brake command was **0.0225** around 20.80 seconds.

Those numbers describe speed tracking and pedal demand. They don't automatically establish passenger comfort. I'd need to measure acceleration and jerk for that.

### Holding 15 km/h (21–27 s)

Once the target stopped changing, the car settled inside the ±2% band after **0.30 seconds**. The average absolute error during this stage was just **0.144 km/h**. At the last sample, the speed was **15.063 km/h** against a target of 15 km/h.

This is the stage where my controller tracked best. But the last error is a finite-run measurement, not proof that theoretical steady-state error is exactly zero.

## Compared with my earlier staged run

| Metric | Earlier run (legacy) | Latest run |
| --- | ---: | ---: |
| Overall MAE (km/h) | 0.967 | 0.984 |
| Overall RMSE (km/h) | 2.063 | 2.172 |
| Overall IAE (km/h·s) | 26.118 | 26.559 |
| 20 → 30 km/h settling time | 2.20 s | 2.10 s |
| Final 15 km/h stage MAE | 0.200 km/h | 0.144 km/h |
| Final speed | 15.105 km/h | 15.063 km/h |

The new run held 15 km/h more closely, but its total error was slightly higher. I won't treat this as a tuning result because **the old and new experiments used different speed measurements and startup procedures**. The older code included vertical motion in its speed reading; the new code measures horizontal velocity and warms up the vehicle before the test. The gains stayed the same. I need repeat runs with the same setup to distinguish real performance changes from experimental variation.

## How I calculated the metrics

- **MAE:** average of `abs(target − actual speed)` over each stage. Lower means smaller average speed error.
- **RMSE:** square root of average squared speed error. Larger mistakes have extra influence.
- **IAE:** sum of absolute speed error multiplied by the 0.05-second update interval. It accumulates error over time.
- **Rise time:** time taken to go from 10% to 90% of an upward step, interpolated between recorded samples.
- **Overshoot:** the largest speed excess above the target, measured as a percentage of that stage's requested speed change.
- **Settling time:** first moment after which the speed stays within ±2% of the target **until the end of the observed stage**. It isn't a guarantee about the future.
- **Peak brake:** largest commanded braking fraction (0 to 1), not actual vehicle deceleration.

For the moving target during the ramp, I use error metrics rather than step-response rise time and settling time.

## What I'd do next

I'd repeat this exact 27-second profile several times with the same spawn location, initial conditions, gains, and measurement method. If the results are repeatable, I'd measure acceleration and jerk as well as speed error. Only then would I start adjusting one gain at a time.

This project still doesn't maintain its lane: `steer=0.0` means no lateral correction, even if it happened to avoid a collision in this particular run.

## Reproduce the analysis without running CARLA

```powershell
python .\performance_metrics.py .\examples\staged_verified_log.csv
```

For the older experiment:

```powershell
python .\performance_metrics.py .\examples\staged_legacy_log.csv
```
