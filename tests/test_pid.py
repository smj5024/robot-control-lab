from math import radians
from unittest import TestCase

from controllers.traditional.pid import PID, PIDGains
from harness.benchmarks.cartpole import CONTROL_HZ


def state(x=0.0, v=0.0, theta=0.0, omega=0.0):
    return {"x": x, "v": v, "theta": theta, "omega": omega}


class PidTests(TestCase):
    def test_orientation_measured_rates_and_unclipped_request(self):
        policy = PID()
        gains = policy.parameters()
        self.assertEqual(policy.act(state()), 0.0)
        self.assertAlmostEqual(
            policy.act(state(theta=radians(3))), gains["angle_kp"] * radians(3)
        )
        self.assertAlmostEqual(policy.act(state(omega=-0.2)), -0.2 * gains["angle_kd"])
        self.assertAlmostEqual(
            policy.act(state(v=0.15)), 0.15 * gains["angle_kp"] * gains["position_kd"]
        )
        self.assertGreater(policy.act(state(theta=0.4)), 10)

    def test_outer_integral_grows_per_tick_and_resets(self):
        policy = PID()
        gains = policy.gains
        offset = 0.1
        first = policy.act(state(x=offset))
        second = policy.act(state(x=offset))
        delta = gains.angle_kp * gains.position_ki * offset / CONTROL_HZ
        self.assertAlmostEqual(first, gains.angle_kp * gains.position_kp * offset + delta)
        self.assertAlmostEqual(second - first, delta)
        policy.reset()
        self.assertEqual(policy.act(state(x=offset)), first)

    def test_tilt_saturation_blocks_additional_integral_and_allows_reversal(self):
        default = PID()
        limit = default.gains.angle_kp * default.gains.tilt_limit_rad
        self.assertAlmostEqual(default.act(state(x=3)), limit)
        self.assertAlmostEqual(default.act(state(x=-3)), -limit)
        policy = PID(
            PIDGains(
                position_kp=0,
                position_ki=1,
                position_kd=0,
                angle_kp=10,
                angle_kd=0,
                tilt_limit_rad=0.09,
            )
        )
        first = policy.act(state(x=-1))
        self.assertAlmostEqual(first, -10 / CONTROL_HZ)
        for _ in range(30):
            self.assertEqual(policy.act(state(x=-1)), first)
        self.assertAlmostEqual(policy.act(state(x=1)), 0)

    def test_force_saturation_blocks_outward_integration_and_releases_while_saturated(self):
        for sign in (1, -1):
            with self.subTest(sign=sign):
                policy = PID(
                    PIDGains(
                        position_kp=0, position_ki=1, position_kd=0, angle_kp=10, angle_kd=0
                    )
                )
                for _ in range(30):
                    self.assertEqual(policy.act(state(x=sign, theta=2 * sign)), 20 * sign)
                inward = policy.act(state(x=-sign, theta=2 * sign))
                self.assertAlmostEqual(inward, (20 - 10 / CONTROL_HZ) * sign)
                self.assertAlmostEqual(policy.act(state()), -10 * sign / CONTROL_HZ)

    def test_snapshot_includes_frozen_development_design(self):
        settings = PID().parameters()
        self.assertEqual(
            tuple(
                settings[key]
                for key in ("position_kp", "position_ki", "position_kd", "angle_kp", "angle_kd")
            ),
            (0.111, 0.00444, 0.148, 44.3, 8.6),
        )
        self.assertAlmostEqual(settings["tilt_limit_rad"], radians(12.0))
        self.assertAlmostEqual(settings["dt_s"], 1 / CONTROL_HZ)
        self.assertEqual(settings["antiwindup_force_limit_n"], 10.0)
