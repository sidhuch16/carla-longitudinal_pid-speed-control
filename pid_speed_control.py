"""My staged PID speed-control experiment in CARLA 0.9.16.

I ask the car to reach 10, 20, then 30 km/h before gradually slowing
it to 15 km/h. This is a throttle-and-brake experiment only: steering
stays at zero, and the car does not detect or avoid obstacles.

With CARLA running, start the experiment using:
    python pid_speed_control.py

The measurements go to results/staged_log.csv and staged_metrics.csv.
"""

from __future__ import annotations

import argparse
import csv
import math
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

from performance_metrics import analyze_records, print_report, save_metrics

# These are the same gains I used in my original PID-only experiment.
DT = 0.05                       # 20 simulation ticks per second
KP = 0.20
KI = 0.03
KD = 0.01
DERIVATIVE_FILTER_TAU = 0.30    # seconds
INTEGRAL_LIMIT = 50.0
SETTLING_TOLERANCE = 0.02        # +/-2% of target speed
WARMUP_SECONDS = 1.0            # settle vehicle physics before measurements
PRINT_INTERVAL_TICKS = 10       # print once per 0.5 simulated seconds

LOG_COLUMNS = [
    "step", "sim_time_s", "run_duration_s", "dt_s",
    "stage", "stage_type", "stage_start_s", "stage_end_s",
    "stage_target_kmh", "target_speed_kmh", "speed_kmh", "error_kmh",
    "p_term", "i_term", "d_term", "controller_output",
    "throttle", "brake", "x", "y", "z", "collision_detected",
]


@dataclass(frozen=True)
class SpeedStage:
    """One part of my 27-second speed schedule.

    Most stages hold one target. The ramp is different: it starts at one
    speed and gradually moves to another over its time interval.
    """

    name: str
    start_s: float
    end_s: float
    kind: str                     # 'step', 'ramp', or 'hold'
    target_kmh: float
    start_speed_kmh: Optional[float] = None

    def target_at(self, sim_time_s: float) -> float:
        if self.kind != "ramp":
            return self.target_kmh
        fraction = (sim_time_s - self.start_s) / (self.end_s - self.start_s)
        fraction = max(0.0, min(1.0, fraction))
        return self.start_speed_kmh + fraction * (
            self.target_kmh - self.start_speed_kmh
        )


def build_staged_profile() -> list[SpeedStage]:
    """Keep the entire staged test in one place.

    The controller and CSV use this same schedule, so I don't have to
    remember to update a separate list of analysis stages.
    """
    return [
        SpeedStage("0_to_10", 0.0, 6.0, "step", 10.0),
        SpeedStage("10_to_20", 6.0, 12.0, "step", 20.0),
        SpeedStage("20_to_30", 12.0, 18.0, "step", 30.0),
        SpeedStage("ramp_30_to_15", 18.0, 21.0, "ramp", 15.0, 30.0),
        SpeedStage("hold_15", 21.0, 27.0, "hold", 15.0),
    ]


def active_stage(stages: list[SpeedStage], t: float) -> SpeedStage:
    for stage in stages:
        if stage.start_s <= t < stage.end_s:
            return stage
    raise ValueError(f"No target-speed stage is defined at t={t:.3f} s")


class PIDController:
    """Turn the speed error into one throttle-or-brake command.

    Positive values ask for throttle; negative values ask for braking.
    The gains, derivative filter, and anti-windup are my PID-only baseline.
    """

    def __init__(self) -> None:
        self.integral = 0.0
        self.previous_speed: Optional[float] = None
        self.filtered_derivative = 0.0
        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0

    def calculate(self, target_kmh: float, measured_kmh: float, dt: float) -> float:
        error = target_kmh - measured_kmh
        p = KP * error

        # Look at how the actual speed changes, rather than differentiating
        # the target. Otherwise a sudden target change can make D spike.
        d = 0.0
        if self.previous_speed is not None:
            raw_derivative = -(measured_kmh - self.previous_speed) / dt
            alpha = dt / (DERIVATIVE_FILTER_TAU + dt)
            self.filtered_derivative += alpha * (
                raw_derivative - self.filtered_derivative
            )
            d = KD * self.filtered_derivative
        self.previous_speed = measured_kmh

        # Don't let the integral keep building in the same direction when
        # the pedal command is already at its limit.
        candidate_integral = max(
            -INTEGRAL_LIMIT, min(INTEGRAL_LIMIT, self.integral + error * dt)
        )
        candidate_command = p + KI * candidate_integral + d
        if (
            -1.0 < candidate_command < 1.0
            or (candidate_command >= 1.0 and error < 0.0)
            or (candidate_command <= -1.0 and error > 0.0)
        ):
            self.integral = candidate_integral

        self.p_term = p
        self.i_term = KI * self.integral
        self.d_term = d
        return self.p_term + self.i_term + self.d_term


def horizontal_speed_kmh(vehicle) -> float:
    """Measure movement across the road, not movement up or down.

    This returns a positive speed even in reverse, which is fine for the
    forward-driving experiment I'm running here.
    """
    v = vehicle.get_velocity()
    return 3.6 * math.hypot(v.x, v.y)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--no-realtime", action="store_true",
        help="do not add a wall-clock sleep between simulation ticks",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    stages = build_staged_profile()
    duration = stages[-1].end_s
    output_dir = Path(__file__).resolve().parent / "results"
    output_dir.mkdir(exist_ok=True)
    log_path = output_dir / "staged_log.csv"
    metrics_path = output_dir / "staged_metrics.csv"

    # Import CARLA here so I can still analyze old CSV files on a computer
    # that doesn't have the simulator installed.
    try:
        import carla
    except ImportError as exc:
        raise SystemExit(
            "The CARLA Python API is missing. Activate your carla-env environment."
        ) from exc

    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)
    world = client.get_world()
    original_settings = world.get_settings()
    vehicle = None
    collision_sensor = None
    collision_event = threading.Event()
    collision_details = {}
    rows = []
    file_handle = None

    print(f"\nStaged profile | Duration: {duration:g} s | Timestep: {DT} s")
    print("PID-only longitudinal control (feedforward OFF, steering fixed at zero)")

    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = DT
        world.apply_settings(settings)

        vehicle_bp = world.get_blueprint_library().find("vehicle.tesla.model3")
        spawn_transform = world.get_map().get_spawn_points()[0]
        vehicle = world.try_spawn_actor(vehicle_bp, spawn_transform)
        if vehicle is None:
            raise RuntimeError("Spawn point 0 is occupied; free it and try again.")
        vehicle.set_autopilot(False)
        spectator = world.get_spectator()

        # Let the car settle onto the road before starting the timer.
        # My old speed reading accidentally counted this falling motion.
        vehicle.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
        for _ in range(round(WARMUP_SECONDS / DT)):
            world.tick()

        collision_bp = world.get_blueprint_library().find("sensor.other.collision")
        collision_sensor = world.spawn_actor(
            collision_bp, carla.Transform(), attach_to=vehicle
        )

        def on_collision(event) -> None:
            # CARLA handles sensor callbacks separately, so just record the
            # collision here and deal with stopping in the main loop.
            if not collision_event.is_set():
                collision_details["type"] = event.other_actor.type_id
                collision_event.set()

        collision_sensor.listen(on_collision)
        pid = PIDController()

        file_handle = log_path.open("w", newline="", encoding="utf-8")
        writer = csv.DictWriter(file_handle, fieldnames=LOG_COLUMNS)
        writer.writeheader()

        for step in range(round(duration / DT)):
            iteration_start = time.perf_counter()
            t = round(step * DT, 6)
            stage = active_stage(stages, t)
            target = stage.target_at(t)
            speed = horizontal_speed_kmh(vehicle)
            error = target - speed

            command = pid.calculate(target, speed, DT)
            throttle = max(0.0, min(1.0, command))
            brake = max(0.0, min(1.0, -command))
            location = vehicle.get_location()

            row = {
                "step": step, "sim_time_s": t,
                "run_duration_s": duration, "dt_s": DT,
                "stage": stage.name, "stage_type": stage.kind,
                "stage_start_s": stage.start_s, "stage_end_s": stage.end_s,
                "stage_target_kmh": stage.target_kmh,
                "target_speed_kmh": target, "speed_kmh": speed,
                "error_kmh": error,
                "p_term": pid.p_term, "i_term": pid.i_term,
                "d_term": pid.d_term, "controller_output": command,
                "throttle": throttle, "brake": brake,
                "x": location.x, "y": location.y, "z": location.z,
                "collision_detected": 0,
            }

            # One PID decision, one simulation tick. This keeps timing clear.
            vehicle.apply_control(carla.VehicleControl(
                throttle=throttle, brake=brake, steer=0.0
            ))
            world.tick()

            if collision_event.is_set():
                row["collision_detected"] = 1
            writer.writerow(row)
            rows.append(row)

            if step % PRINT_INTERVAL_TICKS == 0:
                print(
                    f"t={t:5.2f}s  target={target:5.2f}  "
                    f"speed={speed:6.2f} km/h  error={error:+6.2f}  "
                    f"P={pid.p_term:+.3f} I={pid.i_term:+.3f} "
                    f"D={pid.d_term:+.3f}  throttle={throttle:.3f} "
                    f"brake={brake:.3f}"
                )
                file_handle.flush()

            if collision_event.is_set():
                print(f"Collision with {collision_details.get('type', 'unknown')}.")
                print("Stopping the run; incomplete stage metrics will be marked partial.")
                vehicle.apply_control(carla.VehicleControl(
                    throttle=0.0, brake=1.0, steer=0.0
                ))
                break

            transform = vehicle.get_transform()
            chase_location = transform.transform(carla.Location(x=-8, z=4))
            spectator.set_transform(carla.Transform(
                chase_location,
                carla.Rotation(pitch=-15, yaw=transform.rotation.yaw),
            ))

            if not args.no_realtime:
                elapsed = time.perf_counter() - iteration_start
                time.sleep(max(0.0, DT - elapsed))

    finally:
        # Always restore CARLA's original settings and clean up the actors,
        # even if I stop the experiment early.
        if file_handle is not None:
            file_handle.flush()
            file_handle.close()
        if collision_sensor is not None:
            collision_sensor.stop()
            collision_sensor.destroy()
        if vehicle is not None:
            vehicle.destroy()
        world.apply_settings(original_settings)

        if rows:
            metrics = analyze_records(rows, DT, SETTLING_TOLERANCE)
            save_metrics(metrics, metrics_path)
            print_report(metrics)
            print(f"\nRaw log: {log_path}")
            print(f"Metrics: {metrics_path}")


if __name__ == "__main__":
    main()
