from math import inf, nan, radians
from unittest import TestCase

from controllers.traditional.lqr import LQR


class LqrTests(TestCase):
    def test_gain_matches_animation_for_default_and_custom_weights(self):
        # Values from designLqr() in cartpole-lqr.html, using Euler A_d, B_d at 15 Hz.
        for controller, expected in (
            (LQR(), (-2.1240806618, -4.2008120075, -39.7088458047, -10.4076570302)),
            (
                LQR(q_angle=12.5, r_force=0.35),
                (-1.2154022607, -2.6746591139, -32.7919798415, -8.4056876065),
            ),
        ):
            self.assertIsInstance(controller.gain, tuple)
            for actual, reference in zip(controller.gain, expected, strict=True):
                self.assertAlmostEqual(actual, reference, delta=1e-8)

    def test_feedback_uses_named_state_fields_and_returns_unclipped_force(self):
        controller = LQR()
        observation = {"omega": 0.0, "theta": radians(5), "v": 0.0, "x": 0.0}
        self.assertAlmostEqual(controller.act(observation), 3.4652505073, delta=1e-8)
        for key, gain in zip(("x", "v", "theta", "omega"), controller.gain, strict=True):
            unit_state = dict.fromkeys(observation, 0.0)
            unit_state[key] = 1.0
            self.assertAlmostEqual(controller.act(unit_state), -gain)
        controller.reset()
        self.assertGreater(controller.act({**observation, "theta": 0.5}), 10.0)
        self.assertEqual(controller.act(dict.fromkeys(observation, 0.0)), 0.0)

    def test_cost_weights(self):
        self.assertTrue(all(value < 0 for value in LQR(q_angle=0).gain))
        for cost in (
            {"q_angle": -1.0},
            {"q_angle": nan},
            {"q_angle": "1"},
            {"r_force": 0.0},
            {"r_force": -1.0},
            {"r_force": inf},
            {"r_force": True},
        ):
            with self.subTest(cost=cost), self.assertRaises(ValueError):
                LQR(**cost)
