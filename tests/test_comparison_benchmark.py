"""Tests for disturbance superposition, recovery time, report breakdown, and 24-case suite."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from harness.benchmarks.cartpole import (
    CONTROL_HZ,
    DURATION_S,
    DWELL_STEPS,
    FORCE_LIMIT,
    PHYSICS_HZ,
    CartPole,
    DisturbedCartPole,
)
from harness.cartpole_comparison import (
    EVAL_SEEDS,
    PULSE_DURATION_STEPS,
    PULSE_START_STEP,
    build_comparison_cases,
    build_development_cases,
    development_case_keys,
)
from harness.report import summarize
from harness.runner import Case, StepInput, run_episode


class _ConstantPolicy:
    def __init__(self, force: float) -> None:
        self.force = force

    def reset(self) -> None:
        pass

    def act(self, observation) -> float:
        return self.force


def test_disturbance_adds_after_motor_saturation_and_effort_uses_motor_force_only() -> None:
    # Request +25 N (clips to +10 N motor force), add -10 N external disturbance -> net 0 N.
    inputs = (StepInput(disturbance=(-10.0,)),) + (StepInput(),) * 2
    case = Case("dist-cancel", 0, (0.0, 0.0, 0.0, 0.0), inputs)
    episode = run_episode(DisturbedCartPole, lambda: _ConstantPolicy(25.0), case)

    step0 = episode["trace"][0]
    assert step0["requested_action"] == 25.0
    assert step0["applied_action"] == FORCE_LIMIT
    assert step0["disturbance"] == [-10.0]
    # Net horizontal force was 0 N during step 0, so cart and pole stay exactly at rest.
    after0 = step0["state_after"]
    assert after0["x"] == pytest.approx(0.0, abs=1e-12)
    assert after0["v"] == pytest.approx(0.0, abs=1e-12)
    assert after0["theta"] == pytest.approx(0.0, abs=1e-12)
    assert after0["omega"] == pytest.approx(0.0, abs=1e-12)
    # Control effort integrates squared motor force (+10 N)^2 over 3 control steps (0.2 s),
    # excluding the external -10 N disturbance.
    expected_effort = (FORCE_LIMIT**2) * (3 / CONTROL_HZ)
    assert episode["metrics"]["control_effort"] == pytest.approx(expected_effort, rel=1e-12)


def test_legacy_cartpole_still_rejects_disturbance() -> None:
    env = CartPole()
    env.reset((0.0, 0.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="no external disturbance"):
        env.advance(0.0, (1.0,))


def test_recovery_time_requires_375_consecutive_physics_steps_after_pulse_end() -> None:
    # Apply a 3-step pulse at steps 30..32 (t = 2.0..2.2 s) that is exactly cancelled by a
    # policy applying -F_dist during those steps, leaving the cart upright at rest after t=2.2s.
    class _CancelPulsePolicy:
        def __init__(self) -> None:
            self._step = 0

        def reset(self) -> None:
            self._step = 0

        def act(self, observation) -> float:
            step = self._step
            self._step += 1
            return (
                -2.0
                if PULSE_START_STEP <= step < PULSE_START_STEP + PULSE_DURATION_STEPS
                else 0.0
            )

    inputs = tuple(
        StepInput(
            disturbance=(2.0,)
            if PULSE_START_STEP <= step < PULSE_START_STEP + PULSE_DURATION_STEPS
            else ()
        )
        for step in range(CONTROL_HZ * DURATION_S)
    )
    case = Case("pulse-recover", 1, (0.0, 0.0, 0.0, 0.0), inputs)
    episode = run_episode(DisturbedCartPole, _CancelPulsePolicy, case)
    assert episode["status"] == "success"
    # First 375 post-pulse physics steps confirm recovery at t = 2.2 + 0.5 = 2.7 s -> 0.5 s.
    assert episode["metrics"]["recovery_time"] == pytest.approx(
        DWELL_STEPS / PHYSICS_HZ, abs=1e-12
    )

    # Now drift slightly so the cart leaves the ±0.02 m band before reaching 375 post-pulse steps
    # and never returns -> unrecovered (recovery_time is None).
    drift_case = Case("pulse-unrecovered", 2, (0.0, 0.05, 0.0, 0.0), inputs)
    unrecovered = run_episode(DisturbedCartPole, _CancelPulsePolicy, drift_case)
    assert unrecovered["metrics"]["recovery_time"] is None


def test_report_separates_no_event_and_unrecovered_episodes_when_enabled() -> None:
    manifest = {
        "protocol": {"id": "p", "report_recovery_events": True},
        "cases": [
            {"scenario": "quiet", "seed": 1, "inputs": [{"disturbance": [], "noise": []}]},
            {"scenario": "pulse", "seed": 1, "inputs": [{"disturbance": [3.0], "noise": []}]},
            {"scenario": "pulse", "seed": 2, "inputs": [{"disturbance": [-3.0], "noise": []}]},
        ],
        "controllers": [
            {"id": "lqr", "family": "traditional", "training_seed": None, "revision": "v1"},
        ],
    }
    episodes = [
        {
            "scenario": "quiet",
            "seed": 1,
            "controller_id": "lqr",
            "status": "success",
            "reason": "stable_at_horizon",
            "metrics": {"tracking_error": 0.01, "control_effort": 1.0, "recovery_time": None},
            "trace": [],
        },
        {
            "scenario": "pulse",
            "seed": 1,
            "controller_id": "lqr",
            "status": "success",
            "reason": "stable_at_horizon",
            "metrics": {"tracking_error": 0.02, "control_effort": 2.0, "recovery_time": 1.25},
            "trace": [],
        },
        {
            "scenario": "pulse",
            "seed": 2,
            "controller_id": "lqr",
            "status": "timeout",
            "reason": "step_limit",
            "metrics": {"tracking_error": 0.05, "control_effort": 3.0, "recovery_time": None},
            "trace": [],
        },
    ]
    report = summarize(manifest, episodes)
    rows = {row["scenario"]: row for row in report["by_controller"]}

    assert rows["quiet"]["recovery_events"] == {
        "disturbed_episodes": 0,
        "recovered": 0,
        "unrecovered": 0,
        "no_event": 1,
        "unrecovered_rate": None,
    }
    assert rows["pulse"]["recovery_events"] == {
        "disturbed_episodes": 2,
        "recovered": 1,
        "unrecovered": 1,
        "no_event": 0,
        "unrecovered_rate": 0.5,
    }


def test_frozen_comparison_cases_are_balanced_varied_and_isolated_from_dev() -> None:
    eval_cases = build_comparison_cases()
    dev_cases = build_development_cases()
    assert len(eval_cases) == 24
    assert len(dev_cases) == 16

    eval_keys = {(c.scenario, c.seed) for c in eval_cases}
    dev_keys = set(development_case_keys())
    assert eval_keys.isdisjoint(dev_keys)

    by_scenario: dict[str, list[Case]] = {}
    for case in eval_cases:
        by_scenario.setdefault(case.scenario, []).append(case)
    assert list(by_scenario) == [
        "small-tilt",
        "large-tilt",
        "noisy-upright",
        "impulse-disturbance",
    ]
    for scenario, group in by_scenario.items():
        assert tuple(c.seed for c in group) == EVAL_SEEDS
        if scenario in ("small-tilt", "large-tilt", "noisy-upright"):
            thetas = [c.initial_state[2] for c in group]
            assert sum(t > 0 for t in thetas) == 3
            assert sum(t < 0 for t in thetas) == 3
            assert len({round(abs(t), 6) for t in thetas}) == 3
        else:
            pulses = [c.inputs[PULSE_START_STEP].disturbance[0] for c in group]
            assert all(c.initial_state == (0.0, 0.0, 0.0, 0.0) for c in group)
            assert sum(f > 0 for f in pulses) == 3
            assert sum(f < 0 for f in pulses) == 3
            assert len({round(abs(f), 6) for f in pulses}) == 3
            for case in group:
                for step_idx, step in enumerate(case.inputs):
                    if PULSE_START_STEP <= step_idx < PULSE_START_STEP + PULSE_DURATION_STEPS:
                        assert len(step.disturbance) == 1 and step.disturbance[0] != 0.0
                    else:
                        assert step.disturbance == ()


def test_legacy_recorded_run_still_verifies_if_present() -> None:
    from harness.study import verify
    from replay.loader import resolve_default_episodes_path

    episodes_path = resolve_default_episodes_path()
    if episodes_path is None:
        pytest.skip("Legacy runs/cartpole-pid-lqr-20261129 not present.")
    run_dir: Path = episodes_path.parent
    report = verify(run_dir)
    assert "recovery_events" not in report["by_controller"][0]
    assert math.isclose(report["by_controller"][0]["stability_rate"], 1.0)


def test_formal_comparison_end_to_end_verifies_and_is_reproducible(tmp_path: Path) -> None:
    import json

    from controllers.rl import DEFAULT_TRAINING_SEEDS, default_weight_path
    from harness.cartpole_comparison import run_cartpole_comparison
    from harness.study import verify

    if not all(default_weight_path(s).is_file() for s in DEFAULT_TRAINING_SEEDS):
        pytest.skip("Frozen RL weights not present.")

    run_a = tmp_path / "comp-a"
    run_b = tmp_path / "comp-b"
    summary_a = run_cartpole_comparison(run_a)
    verified_a = verify(run_a)
    assert verified_a == summary_a

    summary_b = run_cartpole_comparison(run_b)
    assert summary_b == summary_a
    assert (run_a / "episodes.jsonl").read_bytes() == (run_b / "episodes.jsonl").read_bytes()

    manifest = json.loads((run_a / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["purpose"] == "comparison"
    assert len(manifest["cases"]) == 24
    assert len(manifest["development_cases"]) == 16
    assert len(manifest["controllers"]) == 5
    for seed in DEFAULT_TRAINING_SEEDS:
        entry = manifest["protocol"]["controllers"]["rl"][f"ppo-seed{seed}"]
        assert len(entry["file_sha256"]) == 64
        assert len(entry["inference_sha256"]) == 64
        assert len(entry["weights_sha256"]) == 64

    by_key = {(r["scenario"], r["controller_id"]): r for r in summary_a["by_controller"]}
    assert len(by_key) == 20
    for scenario in ("small-tilt", "large-tilt", "noisy-upright"):
        for cid in ("lqr", "pid", "ppo-seed11", "ppo-seed22", "ppo-seed33"):
            ev = by_key[scenario, cid]["recovery_events"]
            assert ev["no_event"] == 6 and ev["disturbed_episodes"] == 0
            assert ev["unrecovered_rate"] is None
    for cid in ("lqr", "pid", "ppo-seed11", "ppo-seed22", "ppo-seed33"):
        ev = by_key["impulse-disturbance", cid]["recovery_events"]
        assert ev["no_event"] == 0 and ev["disturbed_episodes"] == 6
        assert ev["recovered"] + ev["unrecovered"] == 6
