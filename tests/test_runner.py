"""Contract tests using synthetic scalar state, without robot dynamics."""

import json
import unittest
from functools import partial

from harness.runner import Case, StepInput, run_episode


class SampleBenchmark:
    dt = 0.5
    action_limits = (-1, 1)
    observation_fields = ("reading",)

    def reset(self, initial_state):
        (self.value,) = initial_state

    def observe(self, noise):
        return {"reading": self.value + noise[0], "private_truth": self.value}

    def snapshot(self):
        return {"value": self.value}

    def advance(self, applied_action, disturbance):
        self.value += applied_action + disturbance[0]

    def outcome(self):
        if self.value >= 2:
            return "success", "target"
        if self.value <= -2:
            return "failure", "boundary"
        return None

    def score(self, status, reason, initial, trace):
        applied = [row["applied_action"] for row in trace if row["state_after"] is not None]
        return {
            "tracking_error": None,
            "control_effort": sum(abs(action) for action in applied) * self.dt,
            "recovery_time": None,
        }


class ConstantPolicy:
    def __init__(self, action):
        self.action = action

    def reset(self):
        self.ready = True

    def act(self, observation):
        if not self.ready or set(observation) != {"reading"}:
            raise AssertionError("invalid reset or observation contract")
        return self.action


def sample(steps=3, initial=0):
    return Case("sample", 7, (initial,), [StepInput((0,), (0.1,)) for _ in range(steps)])


class TestRunner(unittest.TestCase):
    def test_both_limit_edges_and_terminal_mask(self):
        for action, applied, status in [(20, 1, "success"), (-20, -1, "failure")]:
            with self.subTest(action=action):
                episode = run_episode(
                    SampleBenchmark, partial(ConstantPolicy, action), sample(2)
                )
                self.assertEqual(episode["status"], status)
                self.assertEqual(episode["initial_state"], {"value": 0})
                self.assertEqual(len(episode["trace"]), 2)
                for index, row in enumerate(episode["trace"]):
                    self.assertEqual(row["step"], index)
                    self.assertEqual(row["observation"], {"reading": index * applied + 0.1})
                    self.assertEqual(row["requested_action"], action)
                    self.assertEqual(row["applied_action"], applied)
                    self.assertEqual(row["state_after"], {"value": (index + 1) * applied})
                self.assertEqual(episode["metrics"]["control_effort"], 1.0)
                self.assertEqual(json.loads(json.dumps(episode, allow_nan=False)), episode)

    def test_initial_terminal_and_unfinished_horizon(self):
        episode = run_episode(SampleBenchmark, lambda: ConstantPolicy(1), sample(initial=2))
        self.assertEqual((episode["status"], episode["trace"]), ("success", []))
        timeout = run_episode(SampleBenchmark, lambda: ConstantPolicy(0), sample())
        self.assertEqual((timeout["status"], timeout["reason"]), ("timeout", "step_limit"))
        self.assertEqual(len(timeout["trace"]), 3)

    def test_replay_ignores_execution_order_and_caller_mutation(self):
        noise = [0.25]
        initial = [0.5]
        inputs = [StepInput([0.1], noise), StepInput([-0.1], [-0.125])]
        case = Case("shared", 3, initial, inputs)
        noise.clear()
        initial.clear()
        inputs.clear()

        def evaluate(action):
            return run_episode(SampleBenchmark, partial(ConstantPolicy, action), case)

        first = [evaluate(0), evaluate(-0.1)]
        self.assertEqual(first, list(reversed([evaluate(-0.1), evaluate(0)])))
        for a, b in zip(first[0]["trace"], first[1]["trace"], strict=True):
            self.assertEqual((a["noise"], a["disturbance"]), (b["noise"], b["disturbance"]))
        self.assertNotEqual(
            first[0]["trace"][-1]["observation"], first[1]["trace"][-1]["observation"]
        )

    def test_invalid_action_is_recorded_and_scored_without_advancing(self):
        for action in [float("nan"), float("-inf"), "bad", True]:
            with self.subTest(action=action):
                episode = run_episode(
                    SampleBenchmark, partial(ConstantPolicy, action), sample()
                )
                self.assertEqual(
                    (episode["status"], episode["reason"]), ("failure", "invalid_policy_action")
                )
                (row,) = episode["trace"]
                self.assertIsNone(row["requested_action"])
                self.assertIsNone(row["applied_action"])
                self.assertIsNone(row["state_after"])
                self.assertEqual(episode["metrics"]["control_effort"], 0)
                json.dumps(episode, allow_nan=False)

    def test_policy_exception_and_immutable_observations(self):
        class WritesObservation(ConstantPolicy):
            def act(self, observation):
                observation["reading"] = 100

        episode = run_episode(SampleBenchmark, lambda: WritesObservation(0), sample())
        self.assertEqual(
            (episode["status"], episode["reason"]),
            ("failure", "policy_action_error: TypeError"),
        )
        self.assertEqual(episode["trace"][0]["observation"], {"reading": 0.1})

        class FailsReset(ConstantPolicy):
            def reset(self):
                raise RuntimeError

        episode = run_episode(SampleBenchmark, lambda: FailsReset(0), sample())
        self.assertEqual(
            (episode["status"], episode["reason"], episode["trace"]),
            ("failure", "policy_reset_error: RuntimeError", []),
        )

    def test_model_and_scoring_errors_do_not_become_controller_losses(self):
        class BrokenDynamics(SampleBenchmark):
            def advance(self, applied_action, disturbance):
                raise ArithmeticError

        with self.assertRaises(ArithmeticError):
            run_episode(BrokenDynamics, lambda: ConstantPolicy(0), sample())

        class BadScores(SampleBenchmark):
            def score(self, status, reason, initial, trace):
                scores = super().score(status, reason, initial, trace)
                scores["control_effort"] = float("nan")
                return scores

        with self.assertRaises(ValueError):
            run_episode(BadScores, lambda: ConstantPolicy(0), sample())
