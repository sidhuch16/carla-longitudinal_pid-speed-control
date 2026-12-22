"""Small standard-library tests; CARLA simulator is not required."""

import unittest

from performance_metrics import analyze_records, first_crossing_time
from pid_speed_control import PIDController, active_stage, build_staged_profile


class SpeedProfileTests(unittest.TestCase):
    def test_staged_profile_transitions(self):
        stages = build_staged_profile()
        self.assertEqual(active_stage(stages, 5.99).target_at(5.99), 10.0)
        self.assertEqual(active_stage(stages, 6.0).target_at(6.0), 20.0)
        self.assertEqual(active_stage(stages, 18.0).target_at(18.0), 30.0)
        self.assertEqual(active_stage(stages, 19.5).target_at(19.5), 22.5)
        self.assertEqual(active_stage(stages, 21.0).target_at(21.0), 15.0)

    def test_initial_pid_saturation_and_antiwindup(self):
        pid = PIDController()
        command = pid.calculate(25.0, 0.0, 0.05)
        self.assertAlmostEqual(command, 5.0)
        self.assertEqual(pid.integral, 0.0)
        self.assertAlmostEqual(pid.d_term, 0.0)


class MetricTests(unittest.TestCase):
    def test_crossing_interpolation(self):
        rows = [
            {"sim_time_s": 0.0, "speed_kmh": 0.0},
            {"sim_time_s": 0.05, "speed_kmh": 10.0},
        ]
        self.assertAlmostEqual(first_crossing_time(rows, 2.5, 1), 0.0125)

    def test_simple_step_metrics(self):
        speeds = [0.0, 5.0, 10.0, 10.0]
        rows = []
        for k, speed in enumerate(speeds):
            rows.append({
                "step": k,
                "sim_time_s": k * 0.05, "run_duration_s": 0.20,
                "stage": "test_step", "stage_type": "step",
                "stage_start_s": 0.0, "stage_end_s": 0.20,
                "stage_target_kmh": 10.0,
                "speed_kmh": speed, "error_kmh": 10.0 - speed,
                "throttle": 0.3, "brake": 0.0,
                "collision_detected": 0,
            })
        metrics = analyze_records(rows, dt=0.05)[0]
        self.assertTrue(metrics["complete"])
        self.assertAlmostEqual(metrics["mae_kmh"], 3.75)
        self.assertAlmostEqual(metrics["iae_kmh_s"], 0.75)
        self.assertAlmostEqual(metrics["rise_time_10_90_s"], 0.08)
        self.assertAlmostEqual(metrics["overshoot_pct_of_step"], 0.0)
        self.assertAlmostEqual(metrics["settling_time_2pct_s"], 0.10)

    def test_collision_makes_stage_incomplete(self):
        rows = [{
            "sim_time_s": 0.0, "run_duration_s": 0.10,
            "stage": "test_step", "stage_type": "step",
            "stage_start_s": 0.0, "stage_end_s": 0.10,
            "stage_target_kmh": 10.0,
            "speed_kmh": 0.0, "error_kmh": 10.0,
            "throttle": 1.0, "brake": 0.0,
            "collision_detected": 1,
        }]
        metrics = analyze_records(rows, 0.05)[0]
        self.assertFalse(metrics["complete"])
        self.assertEqual(metrics["settling_time_2pct_s"], "")


if __name__ == "__main__":
    unittest.main()
