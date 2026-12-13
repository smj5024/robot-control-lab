"""核对教学倒立摆的动力学、轨道边界、观测隔离与最终稳定时间。"""

from math import nextafter, pi, sqrt
from unittest import TestCase

from harness.benchmarks.cartpole import (
    CONTROL_HZ,
    DURATION_S,
    PHYSICS_HZ,
    CartPole,
    _motion,
    linear_model,
)
from harness.runner import Case, StepInput, run_episode


class ConstantForce:
    """恒力测试策略。属性 force (float) 为水平推力，单位 N。"""

    def __init__(self, force):
        """记录 force (float，N)，返回 None。"""
        self.force = force

    def reset(self):
        """恒力策略无回合状态，返回 None。"""
        pass

    def act(self, observation):
        """接收 observation (观测映射)，直接返回恒定推力 float（N）。"""
        return self.force


def run_case(state, force, controls=DURATION_S * CONTROL_HZ):
    """按 state (初态元组)、force (float，N)、controls (int，拍数) 返回回合字典。"""
    case = Case("physics", 0, state, (StepInput(),) * controls)
    return run_episode(CartPole, lambda: ConstantForce(force), case)


class TestCartPole(TestCase):
    """倒立摆物理与判分测试，沿用 unittest.TestCase 的执行方式。"""

    def test_upright_linearization_and_acceleration_signs(self):
        """核对直立点线性化矩阵和小车、摆杆加速度的正负号，返回 None。"""
        upright = (0.0, 0.0, 0.0, 0.0)
        self.assertEqual(_motion(upright, 0), upright)
        # 水平正向力使小车向右加速，摆杆向左倾。
        d = _motion(upright, 1)
        self.assertAlmostEqual(d[1], 40 / 41)
        self.assertAlmostEqual(d[3], -60 / 41)
        a, b = linear_model()
        self.assertEqual(d, b)
        epsilon = 1e-6
        for j in range(4):
            left, right = list(upright), list(upright)
            left[j], right[j] = -epsilon, epsilon
            low, high = _motion(left, 0), _motion(right, 0)
            for i in range(4):
                self.assertAlmostEqual(
                    a[i][j], (high[i] - low[i]) / (2 * epsilon), places=8
                )

    def test_observation_noise_cannot_change_the_scored_state(self):
        """验证观测噪声不会改变计分使用的真实状态，返回 None。"""
        model = CartPole()
        model.reset((0.2, 0.0, 0.1, -0.5))
        self.assertEqual(
            model.observe((0.5, -1, 0.1, 1.5)),
            {"x": 0.7, "v": -1.0, "theta": 0.2, "omega": 1.0},
        )
        self.assertEqual(model.snapshot()["theta"], 0.1)
        with self.assertRaises(ValueError):
            model.observe((1.0,))
        with self.assertRaises(ValueError):
            model.advance(0.0, (1.0,))

    def test_exact_limits_are_in_bounds_and_initial_failure_has_no_exposure(self):
        """核对临界值仍在界内、初态已失败时没有执行量，返回 None。"""
        model = CartPole()
        for sign in (1, -1):
            model.reset((sign * 2.4, 0, sign * pi / 2, 0))
            self.assertIsNone(model.outcome())
            outside = nextafter(pi / 2, float("inf"))
            episode = run_case((0, 0, sign * outside, 0), 0)
            self.assertEqual(episode["reason"], "pole_out_of_bounds")
            self.assertEqual(episode["trace"], [])
            self.assertEqual(episode["metrics"]["control_effort"], 0.0)
            self.assertIsNone(episode["metrics"]["tracking_error"])

    def test_crossing_stops_within_one_control_interval_and_scores_its_duration(self):
        """核对一拍内越界会立即停止，且只在实际经过的时间内计分，返回 None。"""
        # 到达轨道边界不足一个物理步，限幅由运行器执行。
        episode = run_case((2.39999, 1.0, 0.01, 0.0), 100)
        self.assertEqual(
            (episode["status"], episode["reason"]), ("failure", "cart_out_of_bounds")
        )
        (row,) = episode["trace"]
        sample = row["state_after"]
        self.assertEqual(
            (row["requested_action"], row["applied_action"]), (100.0, 10.0)
        )
        self.assertEqual(sample["time_s"], 1 / PHYSICS_HZ)
        self.assertEqual(sample["physics_steps"], 1)
        self.assertAlmostEqual(episode["metrics"]["control_effort"], 100 / PHYSICS_HZ)
        self.assertAlmostEqual(
            episode["metrics"]["tracking_error"], abs(sample["theta"])
        )
        self.assertIsNone(episode["metrics"]["recovery_time"])

        angular = run_case((0, 0, pi / 2 - 0.0001, 1.0), 0)
        self.assertEqual(angular["reason"], "pole_out_of_bounds")
        self.assertEqual(angular["trace"][0]["state_after"]["physics_steps"], 1)

    def test_final_dwell_differs_by_one_physics_sample(self):
        """构造最终稳定时长相差一个物理步的临界样例，返回 None。"""
        # 无外力且杆直立时，小车保持匀速。
        # 令小车恰好在已知两次采样之间通过 x=2 cm 位置。
        n = DURATION_S * PHYSICS_HZ
        speed = 0.005
        for good_steps, expected in [(375, "success"), (374, "timeout")]:
            with self.subTest(good_steps=good_steps):
                crossing_time = (n - good_steps + 0.5) / PHYSICS_HZ
                episode = run_case((0.02 + speed * crossing_time, -speed, 0, 0), 0)
                final = episode["trace"][-1]["state_after"]
                self.assertEqual(episode["status"], expected)
                self.assertEqual(final["time_s"], DURATION_S)
                self.assertEqual(final["stable_dwell_s"], good_steps / PHYSICS_HZ)
                self.assertAlmostEqual(
                    final["x"], 0.02 + speed * (crossing_time - DURATION_S)
                )
        left_band = run_case((0, 0.005, 0, 0), 0)
        self.assertEqual(left_band["status"], "timeout")
        self.assertEqual(left_band["trace"][-1]["state_after"]["stable_dwell_s"], 0.0)

    def test_no_success_before_horizon_and_scoring_reconstructible(self):
        """核对完整回合结束前不提前成功，且能从记录重建指标，返回 None。"""
        short = run_case((0.02, 0, 0, 0), 0, controls=10)
        self.assertEqual(short["status"], "timeout")
        self.assertGreater(short["trace"][-1]["state_after"]["stable_dwell_s"], 0.5)
        episode = run_case((0, 0, 0.01, 0), -2, controls=2)
        final = episode["trace"][-1]["state_after"]
        self.assertAlmostEqual(
            episode["metrics"]["tracking_error"],
            sqrt(final["angle_sq_sum"] / final["physics_steps"]),
        )
        self.assertAlmostEqual(
            episode["metrics"]["control_effort"], 4 * final["time_s"]
        )
