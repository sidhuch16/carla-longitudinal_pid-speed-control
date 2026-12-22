# Understanding the PID Controller I Used

When I started learning vehicle control, the idea of PID felt abstract. It became easier once I treated it as a repeated decision: **how much should the car accelerate or slow down to reach the speed I asked for?**

This project only handles **longitudinal speed**—throttle and braking. It doesn't turn the steering wheel.

## The basic feedback loop

Every **0.05 simulated seconds**, the program:

1. Gets the target speed for the current stage.
2. Measures how fast the vehicle is moving across the ground.
3. Calculates the difference: `error = target - actual`.
4. Uses P, I, and D to decide whether to accelerate or brake.
5. Applies that command and advances CARLA by one simulation tick.
6. Saves the measurement to CSV and repeats.

The next speed reading tells the controller how the last command affected the car. That's what makes it **feedback control**.

## What P, I, and D actually do

The control equation used in this project can be written as:

\[
u = K_p e + K_i \int e\,dt - K_d\frac{dv}{dt}
\]

Here, `e` is target speed minus measured speed, and `u` is a signed pedal command.

**P — React to the error now.** If the car is well below the target, proportional control asks for more throttle. As it gets closer, that contribution becomes smaller. My starting value is `Kp = 0.20`.

**I — Remember the error.** A car still needs some throttle to cruise even when its speed is nearly correct. Integral control accumulates earlier errors and helps supply the steady control effort needed. My starting value is `Ki = 0.03`.

**D — Notice how quickly speed is changing.** If the car is accelerating quickly toward the target, derivative control can reduce the demand before it overshoots. My starting value is `Kd = 0.01`.

The code calculates D from the **measured speed**, not from the error. That detail matters: if I suddenly change the target from 10 to 20 km/h, the car hasn't physically accelerated yet, so I don't want the derivative term to spike just because the target jumped.

## Why I filtered D

Measuring speed every 0.05 seconds produces small sample-to-sample changes. Differentiating those measurements makes the fluctuations more noticeable.

The raw derivative estimate is:

\[
\dot v \approx \frac{v_k-v_{k-1}}{\Delta t}
\]

I use a simple low-pass filter with `τ = 0.30 s`:

\[
\alpha=\frac{\Delta t}{\tau+\Delta t}
\]

\[
D_{f,k}=D_{f,k-1}+\alpha(D_{raw,k}-D_{f,k-1})
\]

This smooths the derivative contribution. The tradeoff is that filtering also adds a little delay, so it's not something to increase endlessly.

## Why the integral needs a limit

Imagine the target is 30 km/h, but the car is still accelerating with full throttle. If the integral keeps growing without restriction, it may continue asking for excessive throttle even after the car gets close to 30 km/h. That is called **integral windup**.

My controller clamps the integral state to **±50** and uses **conditional anti-windup**: it avoids adding more integral action when the signed output is already saturated and the error would push it further into saturation.

This is the anti-windup behavior from my original baseline, kept intact in the rewritten code.

## How one PID value becomes two pedal commands

PID produces one signed number, `u`:

```python
throttle = max(0.0, min(1.0, u))
brake = max(0.0, min(1.0, -u))
```

If `u` is positive, the car gets throttle. If it's negative, the car gets brake. Both commands are limited to the range `0` to `1`.

These numbers are **pedal commands**, not physical acceleration in m/s². For example, `brake = 0.20` does not necessarily mean 20% of the possible deceleration.

## Why I chose a staged experiment

A constant target speed is a good first test, but it doesn't show how a controller responds when I change my mind. So I used this sequence:

| Time | Command |
| --- | --- |
| 0–6 s | Hold 10 km/h |
| 6–12 s | Hold 20 km/h |
| 12–18 s | Hold 30 km/h |
| 18–21 s | Gradually lower the target from 30 to 15 km/h |
| 21–27 s | Hold 15 km/h |

The gradual change is called a **setpoint ramp**. It's not part of PID itself; it simply determines the speed PID is asked to follow.

## How I judge whether the controller worked

I record the full run rather than judging it from the moving car or a few console messages.

| Measure | Plain-English question | Calculation / convention |
| --- | --- | --- |
| **MAE** | On average, how far was speed from target? | Mean of `abs(error)` |
| **RMSE** | Were there any large errors? | Square root of mean squared error |
| **IAE** | How much error built up over the test? | Sum of `abs(error) × DT` |
| **ISE** | How much did large errors contribute over time? | Sum of `error² × DT` |
| **Rise time** | How quickly did the car complete most of a speed change? | 10–90% of a commanded step |
| **Overshoot** | How far did speed go past the new target? | Percentage of the **step size** |
| **Settling time** | When did speed enter the acceptable band and stay there? | ±2% of target, through the end of that stage |
| **Control effort** | How hard did the controller work? | Peak pedals, average pedals, pedal variation |

For an increasing step, overshoot is:

\[
\%OS=100\frac{\max(0,v_{peak}-v_{target})}{|v_{target}-v_{initial}|}
\]

I don't calculate ordinary step-rise-time or step-overshoot metrics for the **30-to-15 km/h ramp**, because the target is continuously moving during that stage.

A missing settling time doesn't automatically mean the controller is unstable. It means that the speed did not remain inside the chosen band for the rest of that observed stage, or that the stage was interrupted.

## A mistake I learned from: measuring the wrong speed

My older script used the magnitude of all three CARLA velocity components:

```python
3.6 * math.sqrt(vx**2 + vy**2 + vz**2)
```

Right after the car spawned, it dropped slightly toward the road. The vertical motion was counted as speed, even though the car hadn't started driving forward. That affected the first-stage results.

The newer code uses horizontal speed:

```python
3.6 * math.hypot(vx, vy)
```

It also applies the brakes and advances CARLA for one simulated second **before** recording the experiment. That helps the vehicle settle on the road first.

The important point isn't that one formula is universally right for every vehicle; it's that the measurement must represent what I'm trying to control.

## What this experiment doesn't prove

A car can maintain the right speed and still leave its lane. Here, steering is always `0.0`, so the script cannot correct lateral position or avoid a roadside object. A clean 27-second speed run is evidence about **speed tracking during that run**, not evidence of autonomous driving safety.

Also, smooth-looking throttle commands aren't enough to claim good ride comfort. To study comfort properly, I'd measure **acceleration** and **jerk** (how quickly acceleration changes).

## Where I want to take this next

Once the new staged test is repeatable, the next useful experiment is to change **one gain at a time** and compare its rise time, overshoot, settling time, and total error. After that, I can start adding lateral steering control in a separate step.

For the measured numbers and my observations from the earlier run, see [Staged performance results](STAGED_PERFORMANCE.md).
