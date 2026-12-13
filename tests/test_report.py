"""检查对照报告的样本完整性和配对统计。"""

import unittest

from harness.report import index_manifest, summarize


def sample():
    """返回试验清单与逆序回合字典列表组成的元组，供验证重新配对。"""
    manifest = {
        "cases": [
            {"scenario": "push", "seed": 2},
            {"scenario": "push", "seed": 1},
            {"scenario": "quiet", "seed": 1},
        ],
        "controllers": [
            {
                "id": "pid",
                "family": "traditional",
                "training_seed": None,
                "revision": "pid-v1",
            },
            {"id": "rl7", "family": "rl", "training_seed": 7, "revision": "policy-7"},
            {"id": "rl8", "family": "rl", "training_seed": 8, "revision": "policy-8"},
        ],
    }
    episodes = []
    for case in manifest["cases"]:
        for controller in manifest["controllers"]:
            controller_id = controller["id"]
            status = "success"
            if case["scenario"] == "push":
                if case["seed"] == 1 and controller_id == "pid":
                    status = "failure"
                if controller_id == "rl8" or (
                    case["seed"] == 2 and controller_id == "rl7"
                ):
                    status = "timeout"
            episodes.append(
                {
                    **case,
                    "controller_id": controller_id,
                    "status": status,
                    "reason": "fixture",
                    "metrics": {
                        "tracking_error": 4.0 if status == "success" else 0.01,
                        "control_effort": 0.0 if status == "success" else 0.01,
                        "recovery_time": 2.0 if status == "failure" else None,
                    },
                    "trace": [],
                }
            )
    return manifest, list(reversed(episodes))


class ReportTests(unittest.TestCase):
    """报告回归测试，覆盖成功率、条件均值、配对和输入有效性。"""

    def test_status_coverage_conditional_means_and_absent_recoveries(self):
        """检查终止状态覆盖、成功条件均值及无恢复事件，返回 None。"""
        manifest, episodes = sample()
        report = summarize(manifest, episodes)
        indexed = {
            (row["scenario"], row["controller_id"]): row
            for row in report["by_controller"]
        }
        self.assertEqual(len(indexed), 6)
        pid = indexed["push", "pid"]
        self.assertEqual(pid["episodes"], 2)
        self.assertEqual(
            pid["status_counts"], {"success": 1, "failure": 1, "timeout": 0}
        )
        self.assertEqual(pid["stability_rate"], 0.5)
        self.assertEqual(
            pid["tracking_error"], {"mean": 4.0, "observed": 1, "unobserved": 0}
        )
        self.assertEqual(pid["control_effort"]["mean"], 0.0)
        self.assertEqual(
            pid["recovery_time"], {"mean": 2.0, "observed": 1, "unobserved": 1}
        )
        rl8 = indexed["push", "rl8"]
        self.assertEqual(rl8["training_seed"], 8)
        self.assertEqual(rl8["status_counts"]["timeout"], 2)
        self.assertEqual(
            rl8["tracking_error"], {"mean": None, "observed": 0, "unobserved": 0}
        )
        self.assertEqual(
            rl8["recovery_time"], {"mean": None, "observed": 0, "unobserved": 2}
        )

    def test_pair_by_case_keep_training_seeds_separate(self):
        """核对按工况配对且不同训练种子分列，返回 None。"""
        manifest, episodes = sample()
        comparisons = summarize(manifest, episodes)["paired_comparisons"]
        self.assertEqual(len(comparisons), 4)
        push = {row["rl_id"]: row for row in comparisons if row["scenario"] == "push"}
        self.assertEqual(push["rl7"]["pairs"], 2)
        self.assertEqual(
            push["rl7"]["paired_counts"],
            {
                "both_success": 0,
                "traditional_only": 1,
                "rl_only": 1,
                "neither_success": 0,
            },
        )
        self.assertEqual(
            push["rl8"]["stability_rate_difference_rl_minus_traditional"], -0.5
        )

    def test_paired_metric_differences_require_shared_observations(self):
        """验证指标差只计入双方都有有效观测的工况，返回 None。"""
        manifest, episodes = sample()

        def push_rl7_differences():
            """返回推力扰动工况中训练种子 7 与传统对照的差值字典。"""
            rows = summarize(manifest, episodes)["paired_comparisons"]
            row = next(
                row
                for row in rows
                if row["scenario"] == "push" and row["rl_id"] == "rl7"
            )
            return row["paired_metric_differences_rl_minus_traditional"]

        # 两种策略各成功一次，成功样本分别来自不同种子。
        differences = push_rl7_differences()
        for metric in ("tracking_error", "control_effort", "recovery_time"):
            self.assertEqual(
                differences[metric],
                {"mean": None, "observed_pairs": 0, "total_pairs": 2},
            )

        policies = {
            ep["seed"]: ep
            for ep in episodes
            if ep["scenario"] == "push" and ep["controller_id"] == "rl7"
        }
        policies[2]["status"] = "success"
        policies[2]["metrics"].update(tracking_error=2.5, control_effort=1.0)
        # 种子 1 中两者都曾恢复，尽管 PID 最终失败。
        policies[1]["metrics"]["recovery_time"] = 0.25
        differences = push_rl7_differences()
        for metric, expected in (
            ("tracking_error", -1.5),
            ("control_effort", 1.0),
            ("recovery_time", -1.75),
        ):
            self.assertEqual(
                differences[metric],
                {"mean": expected, "observed_pairs": 1, "total_pairs": 2},
            )
        policies[2]["metrics"]["control_effort"] = None
        self.assertEqual(push_rl7_differences()["control_effort"]["observed_pairs"], 0)

    def test_reject_incomplete_duplicate_and_unregistered_episodes(self):
        """检查缺失、重复和未登记回合均被拒绝，返回 None。"""
        manifest, episodes = sample()
        with self.assertRaisesRegex(ValueError, "missing episode"):
            summarize(manifest, episodes[1:])
        with self.assertRaisesRegex(ValueError, "duplicate episode"):
            summarize(manifest, [*episodes, episodes[0]])
        episodes[0]["seed"] = 9
        with self.assertRaisesRegex(ValueError, "outside the manifest"):
            summarize(manifest, episodes)

    def test_explicit_traditional_pair_keeps_existing_reports_and_pairs_by_seed(self):
        """验证传统控制器显式配对时兼容旧报告并按种子比较，返回 None。"""
        manifest, episodes = sample()
        manifest["controllers"].append(
            {
                "id": "lqr",
                "family": "traditional",
                "training_seed": None,
                "revision": "v1",
            }
        )
        # 故意让基线和候选回合的种子顺序不同。
        for case in manifest["cases"]:
            episodes.append(
                {
                    **case,
                    "controller_id": "lqr",
                    "status": "success",
                    "reason": "fixture",
                    "metrics": {
                        "tracking_error": 3 if case["seed"] == 2 else 30,
                        "control_effort": 2 if case["seed"] == 2 else 20,
                        "recovery_time": 1 if case["seed"] == 1 else 10,
                    },
                    "trace": [],
                }
            )
        legacy = summarize(manifest, episodes)
        self.assertNotIn("controller_comparisons", legacy)
        manifest["protocol"] = {
            "controller_pair": {"baseline": "lqr", "candidate": "pid"}
        }
        result = summarize(manifest, episodes)
        rows = {row["scenario"]: row for row in result.pop("controller_comparisons")}
        self.assertEqual(result, legacy)
        self.assertEqual(set(rows), {"push", "quiet"})
        push = rows["push"]
        self.assertEqual((push["baseline_id"], push["candidate_id"]), ("lqr", "pid"))
        self.assertEqual(push["pairs"], 2)
        self.assertEqual(
            push["paired_counts"],
            {
                "both_success": 1,
                "baseline_only": 1,
                "candidate_only": 0,
                "neither_success": 0,
            },
        )
        self.assertEqual(
            push["stability_rate_difference_candidate_minus_baseline"], -0.5
        )
        differences = push["paired_metric_differences_candidate_minus_baseline"]
        for metric, value in (
            ("tracking_error", 1),
            ("control_effort", -2),
            ("recovery_time", 1),
        ):
            self.assertEqual(
                differences[metric],
                {"mean": value, "observed_pairs": 1, "total_pairs": 2},
            )
        self.assertEqual(
            rows["quiet"]["paired_metric_differences_candidate_minus_baseline"][
                "recovery_time"
            ],
            {"mean": None, "observed_pairs": 0, "total_pairs": 1},
        )
        manifest["protocol"]["controller_pair"] = {
            "baseline": "pid",
            "candidate": "lqr",
        }
        reverse = summarize(manifest, episodes)["controller_comparisons"][0]
        self.assertEqual(reverse["paired_counts"]["candidate_only"], 1)
        self.assertEqual(
            reverse["stability_rate_difference_candidate_minus_baseline"], 0.5
        )
        self.assertEqual(
            reverse["paired_metric_differences_candidate_minus_baseline"][
                "control_effort"
            ]["mean"],
            2,
        )

    def test_reject_invalid_controller_pair_at_manifest_preflight(self):
        """检查无效控制器组合在清单预检阶段被拒绝，返回 None。"""
        manifest, _ = sample()
        for pair in (
            None,
            [],
            {},
            {"baseline": "pid"},
            {"baseline": "pid", "candidate": "pid"},
            {"baseline": "pid", "candidate": ""},
            {"baseline": {}, "candidate": "pid"},
            {"baseline": "absent", "candidate": "pid"},
            {"baseline": "pid", "candidate": "rl7"},
            {"baseline": "pid", "candidate": "rl7", "extra": "rl8"},
        ):
            with (
                self.subTest(pair=pair),
                self.assertRaisesRegex(ValueError, "controller_pair"),
            ):
                manifest["protocol"] = {"controller_pair": pair}
                index_manifest(manifest)

    def test_reject_bad_metric_status_and_manifest_rows(self):
        """验证无效指标、终止状态和清单记录被拒绝，返回 None。"""
        manifest, episodes = sample()
        for value in (-1, float("nan"), float("inf"), True, "2"):
            with (
                self.subTest(value=value),
                self.assertRaisesRegex(ValueError, "recovery_time"),
            ):
                episodes[0]["metrics"]["recovery_time"] = value
                summarize(manifest, episodes)
        del episodes[0]["metrics"]["recovery_time"]
        with self.assertRaisesRegex(ValueError, "missing recovery_time"):
            summarize(manifest, episodes)
        episodes[0]["metrics"]["recovery_time"] = None
        episodes[0]["status"] = "aborted"
        with self.assertRaisesRegex(ValueError, "unknown status"):
            summarize(manifest, episodes)
        manifest["controllers"].append(manifest["controllers"][0])
        with self.assertRaisesRegex(ValueError, "duplicate controller"):
            summarize(manifest, episodes)
        manifest["cases"].append(manifest["cases"][0])
        with self.assertRaisesRegex(ValueError, "duplicate manifest case"):
            summarize(manifest, episodes)
