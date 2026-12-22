"""Read a saved CARLA speed-control log and explain the results in numbers.

I can run this script without CARLA. It calculates tracking accuracy,
step-response timing, and pedal-command activity from the saved CSV.

Example:
    python performance_metrics.py results/staged_log.csv
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

METRIC_COLUMNS = [
    "stage", "stage_type", "start_s", "end_s", "expected_samples",
    "recorded_samples", "complete", "target_kmh", "initial_speed_kmh",
    "end_speed_kmh", "last_error_kmh", "last_1s_mean_error_kmh",
    "mae_kmh", "rmse_kmh", "iae_kmh_s", "ise_kmh2_s",
    "max_abs_error_kmh", "max_below_target_kmh", "max_above_target_kmh",
    "rise_time_10_90_s", "overshoot_pct_of_step", "settling_time_2pct_s",
    "peak_throttle", "peak_brake", "mean_throttle", "mean_brake",
    "pedal_total_variation", "saturated_fraction",
]


def first_crossing_time(rows, threshold, direction):
    """Estimate when speed first crossed a threshold between logged samples."""
    for i, row in enumerate(rows):
        distance = direction * (row["speed_kmh"] - threshold)
        if distance < 0:
            continue
        if i == 0:
            return row["sim_time_s"]
        previous = rows[i - 1]
        before = direction * (previous["speed_kmh"] - threshold)
        if before >= 0 or before == distance:
            return row["sim_time_s"]
        fraction = -before / (distance - before)
        return previous["sim_time_s"] + fraction * (
            row["sim_time_s"] - previous["sim_time_s"]
        )
    return None


def analyze_segment(name, kind, start, end, target, rows, dt, tolerance):
    """Summarize one speed stage: errors, response time, and pedal effort."""
    expected = round((end - start) / dt)
    complete = len(rows) == expected and not any(
        row["collision_detected"] for row in rows
    )
    result = {key: "" for key in METRIC_COLUMNS}
    result.update({
        "stage": name, "stage_type": kind, "start_s": start, "end_s": end,
        "expected_samples": expected, "recorded_samples": len(rows),
        "complete": complete,
        "target_kmh": "variable" if kind in ("ramp", "profile") else target,
    })
    if not rows:
        return result

    errors = [row["error_kmh"] for row in rows]
    n = len(rows)
    result.update({
        "initial_speed_kmh": rows[0]["speed_kmh"],
        "end_speed_kmh": rows[-1]["speed_kmh"],
        "last_error_kmh": errors[-1],
        "mae_kmh": sum(map(abs, errors)) / n,
        "rmse_kmh": math.sqrt(sum(e * e for e in errors) / n),
        "iae_kmh_s": sum(map(abs, errors)) * dt,
        "ise_kmh2_s": sum(e * e for e in errors) * dt,
        "max_abs_error_kmh": max(map(abs, errors)),
        "max_below_target_kmh": max(0.0, max(errors)),
        "max_above_target_kmh": max(0.0, -min(errors)),
        "peak_throttle": max(row["throttle"] for row in rows),
        "peak_brake": max(row["brake"] for row in rows),
        "mean_throttle": sum(row["throttle"] for row in rows) / n,
        "mean_brake": sum(row["brake"] for row in rows) / n,
        "pedal_total_variation": sum(
            abs(rows[i]["throttle"] - rows[i - 1]["throttle"])
            + abs(rows[i]["brake"] - rows[i - 1]["brake"])
            for i in range(1, n)
        ),
        "saturated_fraction": sum(
            row["throttle"] >= 0.999 or row["brake"] >= 0.999
            for row in rows
        ) / n,
    })

    # The last second tells me how much error remained near the end.
    # It doesn't prove the error would stay there forever.
    cutoff = rows[-1]["sim_time_s"] - 1.0 + dt / 2.0
    tail = [row["error_kmh"] for row in rows if row["sim_time_s"] >= cutoff]
    result["last_1s_mean_error_kmh"] = sum(tail) / len(tail)

    if kind == "step" and target is not None:
        initial = rows[0]["speed_kmh"]
        delta = target - initial
        if abs(delta) > 1e-9:
            direction = 1.0 if delta > 0 else -1.0
            t10 = first_crossing_time(rows, initial + 0.1 * delta, direction)
            t90 = first_crossing_time(rows, initial + 0.9 * delta, direction)
            if t10 is not None and t90 is not None:
                result["rise_time_10_90_s"] = t90 - t10
            peak_excess = max(
                direction * (row["speed_kmh"] - target) for row in rows
            )
            result["overshoot_pct_of_step"] = (
                max(0.0, peak_excess) / abs(delta) * 100.0
            )

    # I count a stage as settled only if the car stays inside the
    # allowed range for the rest of the recorded stage.
    if complete and kind in ("step", "hold") and target is not None:
        band = tolerance * abs(target)
        outside = [i for i, row in enumerate(rows)
                   if abs(row["speed_kmh"] - target) > band]
        if not outside:
            result["settling_time_2pct_s"] = 0.0
        elif outside[-1] < n - 1:
            result["settling_time_2pct_s"] = (
                rows[outside[-1] + 1]["sim_time_s"] - start
            )
    return result


def analyze_records(rows, dt=0.05, tolerance=0.02):
    """Calculate each stage's results, then a summary of the whole run."""
    if not rows:
        return []
    grouped = {}
    for row in rows:
        grouped.setdefault(row["stage"], []).append(row)

    summaries = []
    for name, group in grouped.items():
        first = group[0]
        kind = first["stage_type"]
        target = first["stage_target_kmh"] if kind != "ramp" else None
        summaries.append(analyze_segment(
            name, kind, first["stage_start_s"], first["stage_end_s"],
            target, group, dt, tolerance,
        ))

    duration = rows[0]["run_duration_s"]
    summaries.append(analyze_segment(
        "TOTAL", "profile", 0.0, duration, None, rows, dt, tolerance,
    ))
    return summaries


def save_metrics(results, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=METRIC_COLUMNS)
        writer.writeheader()
        writer.writerows(results)


def print_report(results):
    print("\nPID-ONLY PERFORMANCE REPORT")
    print("Rise time: 10%-90%; overshoot: % of step; settling: +/-2% of target.")
    print("Missing settling time means it was not observed in the stage.")
    print(f"{'Stage':<18} {'Complete':<9} {'MAE':>8} {'RMSE':>8} "
          f"{'IAE':>9} {'Rise':>8} {'OS%':>8} {'Settle':>8}")
    for item in results:
        def fmt(key):
            v = item[key]
            return "--" if v == "" else f"{float(v):.3f}"
        print(f"{item['stage']:<18} {str(item['complete']):<9} "
              f"{fmt('mae_kmh'):>8} {fmt('rmse_kmh'):>8} "
              f"{fmt('iae_kmh_s'):>9} {fmt('rise_time_10_90_s'):>8} "
              f"{fmt('overshoot_pct_of_step'):>8} "
              f"{fmt('settling_time_2pct_s'):>8}")


def load_log(path):
    """Read the measurements saved by the CARLA experiment."""
    float_fields = {
        "sim_time_s", "run_duration_s", "dt_s", "stage_start_s",
        "stage_end_s", "stage_target_kmh", "target_speed_kmh", "speed_kmh",
        "error_kmh", "p_term", "i_term", "d_term", "controller_output",
        "throttle", "brake", "x", "y", "z",
    }
    with Path(path).open(newline="", encoding="utf-8") as handle:
        data = list(csv.DictReader(handle))
    for row in data:
        for field in float_fields:
            row[field] = float(row[field])
        row["collision_detected"] = int(row["collision_detected"])
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="path to a PID experiment log CSV")
    args = parser.parse_args()
    rows = load_log(args.log)
    if not rows:
        parser.error("the log contains no data rows")
    dt = rows[0]["dt_s"]
    results = analyze_records(rows, dt)
    output = args.log.with_name(args.log.stem.replace("_log", "") + "_metrics.csv")
    save_metrics(results, output)
    print_report(results)
    print(f"\nSaved: {output}")


if __name__ == "__main__":
    main()
