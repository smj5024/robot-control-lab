"""用合成的单变量系统测试公共运行器。"""

import json
import unittest
from functools import partial

from harness.runner import Case, StepInput, run_episode


class SampleBenchmark:
    """模拟标量状态的测试模型。属性 value 保存真值，dt 为时钟周期。"""

    dt = 0.5
    action_limits = (-1, 1)
    observation_fields = ("reading",)

    def reset(self, initial_state):
        """从 initial_state (单元素元组) 还原真值，返回 None。"""
        (self.value,) = initial_state

    def observe(self, noise):
        """传入 noise (单元素元组)，返回含带噪测量和私有真值的字典。"""
        return {"reading": self.value + noise[0], "private_truth": self.value}

    def snapshot(self):
        """返回含当前 value 的字典。"""
        return {"value": self.value}

    def advance(self, applied_action, disturbance):
        """输入 applied_action (float)、disturbance (单元素元组)，累加并返回 None。"""
        self.value += applied_action + disturbance[0]

    def outcome(self):
        """达到上下界时返回状态和原因元组，未达到时返回 None。"""
        if self.value >= 2:
            return "success", "target"
        if self.value <= -2:
            return "failure", "boundary"
        return None

    def score(self, status, reason, initial, trace):
        """传入 status、reason (str)、initial (字典)、trace (步骤列表)，
        返回仅按已执行动作计算开销的指标字典。
        """
        applied = [
            row["applied_action"] for row in trace if row["state_after"] is not None
        ]
        return {
            "tracking_error": None,
            "control_effort": sum(abs(action) for action in applied) * self.dt,
            "recovery_time": None,
        }


class ConstantPolicy:
    """检查初始化和字段可见性的固定动作策略。属性 action 为请求，ready 标记重置结果。"""

    def __init__(self, action):
        """传入 action (任意对象，含无效值测试)，返回 None。"""
        self.action = action

    def reset(self):
        """标记策略已重置，返回 None。"""
        self.ready = True

    def act(self, observation):
        """检查 observation (观测映射) 的字段范围，返回预设动作对象。"""
        if not self.ready or set(observation) != {"reading"}:
            raise AssertionError("invalid reset or observation contract")
        return self.action


def sample(steps=3, initial=0):
    """用 steps (int，步数) 和 initial (数值，起始状态) 创建并返回测试 Case。"""
    return Case(
        "sample", 7, (initial,), [StepInput((0,), (0.1,)) for _ in range(steps)]
    )


class TestRunner(unittest.TestCase):
    """运行器回归测试，涵盖输入保护、失败归类和复算。"""

    def test_both_limit_edges_and_terminal_mask(self):
        """检查正负限幅和终止后的停止行为，返回 None。"""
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
                    self.assertEqual(
                        row["observation"], {"reading": index * applied + 0.1}
                    )
                    self.assertEqual(row["requested_action"], action)
                    self.assertEqual(row["applied_action"], applied)
                    self.assertEqual(
                        row["state_after"], {"value": (index + 1) * applied}
                    )
                self.assertEqual(episode["metrics"]["control_effort"], 1.0)
                self.assertEqual(
                    json.loads(json.dumps(episode, allow_nan=False)), episode
                )

    def test_initial_terminal_and_unfinished_horizon(self):
        """核对初态即终止和未完成时限耗尽两种情况，返回 None。"""
        episode = run_episode(
            SampleBenchmark, lambda: ConstantPolicy(1), sample(initial=2)
        )
        self.assertEqual((episode["status"], episode["trace"]), ("success", []))
        timeout = run_episode(SampleBenchmark, lambda: ConstantPolicy(0), sample())
        self.assertEqual(
            (timeout["status"], timeout["reason"]), ("timeout", "step_limit")
        )
        self.assertEqual(len(timeout["trace"]), 3)

    def test_replay_ignores_execution_order_and_caller_mutation(self):
        """验证调用顺序和外部列表变更不影响重放，返回 None。"""
        noise = [0.25]
        initial = [0.5]
        inputs = [StepInput([0.1], noise), StepInput([-0.1], [-0.125])]
        case = Case("shared", 3, initial, inputs)
        noise.clear()
        initial.clear()
        inputs.clear()

        def evaluate(action):
            """在同一个测试工况施加 action (float)，返回回合记录字典。"""
            return run_episode(SampleBenchmark, partial(ConstantPolicy, action), case)

        first = [evaluate(0), evaluate(-0.1)]
        self.assertEqual(first, list(reversed([evaluate(-0.1), evaluate(0)])))
        for a, b in zip(first[0]["trace"], first[1]["trace"], strict=True):
            self.assertEqual(
                (a["noise"], a["disturbance"]), (b["noise"], b["disturbance"])
            )
        self.assertNotEqual(
            first[0]["trace"][-1]["observation"], first[1]["trace"][-1]["observation"]
        )

    def test_invalid_action_is_recorded_and_scored_without_advancing(self):
        """核对非法控制量被记录为失败且不会推进动力学，返回 None。"""
        for action in [float("nan"), float("-inf"), "bad", True]:
            with self.subTest(action=action):
                episode = run_episode(
                    SampleBenchmark, partial(ConstantPolicy, action), sample()
                )
                self.assertEqual(
                    (episode["status"], episode["reason"]),
                    ("failure", "invalid_policy_action"),
                )
                (row,) = episode["trace"]
                self.assertIsNone(row["requested_action"])
                self.assertIsNone(row["applied_action"])
                self.assertIsNone(row["state_after"])
                self.assertEqual(episode["metrics"]["control_effort"], 0)
                json.dumps(episode, allow_nan=False)

    def test_policy_exception_and_immutable_observations(self):
        """检查策略异常与观测映射只读性，返回 None。"""

        class WritesObservation(ConstantPolicy):
            """继承固定动作属性，故意改写观测的测试策略。"""

            def act(self, observation):
                """尝试改写 observation (只读字典)，预期抛出 TypeError。"""
                observation["reading"] = 100

        episode = run_episode(SampleBenchmark, lambda: WritesObservation(0), sample())
        self.assertEqual(
            (episode["status"], episode["reason"]),
            ("failure", "policy_action_error: TypeError"),
        )
        self.assertEqual(episode["trace"][0]["observation"], {"reading": 0.1})

        class FailsReset(ConstantPolicy):
            """继承固定动作属性，模拟重置失败。"""

            def reset(self):
                """模拟策略初始化异常，抛出 RuntimeError。"""
                raise RuntimeError

        episode = run_episode(SampleBenchmark, lambda: FailsReset(0), sample())
        self.assertEqual(
            (episode["status"], episode["reason"], episode["trace"]),
            ("failure", "policy_reset_error: RuntimeError", []),
        )

    def test_model_and_scoring_errors_do_not_become_controller_losses(self):
        """核对物理错误和计分错误直接抛出，不记成策略失败，返回 None。"""

        class BrokenDynamics(SampleBenchmark):
            """继承测试模型的状态与时钟，模拟动力学错误。"""

            def advance(self, applied_action, disturbance):
                """用 applied_action (float)、disturbance (元组) 模拟异常。"""
                raise ArithmeticError

        with self.assertRaises(ArithmeticError):
            run_episode(BrokenDynamics, lambda: ConstantPolicy(0), sample())

        class BadScores(SampleBenchmark):
            """继承测试模型属性，模拟错误的计分函数。"""

            def score(self, status, reason, initial, trace):
                """用 status、reason (str)、initial (字典)、trace (列表) 计分，
                返回故意包含非有限控制开销的字典。
                """
                scores = super().score(status, reason, initial, trace)
                scores["control_effort"] = float("nan")
                return scores

        with self.assertRaises(ValueError):
            run_episode(BadScores, lambda: ConstantPolicy(0), sample())
