"""End-to-end anchors from the teaching animation, with its fixed weights and clock."""

import json
import math

import pytest

from harness.cartpole_lqr import run_cartpole_lqr
from harness.study import verify


def test_cartpole_animation_regression(tmp_path):
    output = tmp_path / "lqr"
    summary = run_cartpole_lqr(output)
    assert verify(output) == summary
    manifest = json.loads((output / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["purpose"] == "development"
    assert manifest["protocol"]["controller"]["gain"] == pytest.approx(
        (-2.124080662, -4.200812008, -39.708845805, -10.407657030), abs=1e-8
    )
    episodes = [
        json.loads(line)
        for line in (output / "episodes.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    # Initial request, number of clipped control updates, physical endpoint and final dwell.
    expected = {
        "tilt-05deg": (
            "success",
            "stable_at_horizon",
            3.46525051,
            0,
            4500,
            0.001893745,
            0.014348828,
            1644,
        ),
        "tilt-15deg": (
            "success",
            "stable_at_horizon",
            10.39575152,
            1,
            4500,
            0.005953458,
            0.045109969,
            833,
        ),
        "tilt-30deg": (
            "timeout",
            "step_limit",
            20.79150304,
            4,
            4500,
            0.019204281,
            0.145261872,
            28,
        ),
        "tilt-45deg": (
            "failure",
            "cart_out_of_bounds",
            31.18725457,
            11,
            547,
            2.406723507,
            72.157194221,
            0,
        ),
    }
    assert len(episodes) == len(expected)
    assert {e["scenario"] for e in episodes} == set(expected)
    for episode in episodes:
        status, reason, first_n, clipped, steps, x_m, theta_deg, dwell = expected[
            episode["scenario"]
        ]
        assert (episode["status"], episode["reason"]) == (status, reason)
        trace = episode["trace"]
        assert trace[0]["requested_action"] == pytest.approx(first_n, abs=1e-7, rel=0)
        assert sum(s["requested_action"] != s["applied_action"] for s in trace) == clipped
        last = trace[-1]["state_after"]
        assert last["time_s"] == pytest.approx(steps / 750, abs=1e-12, rel=0)
        assert last["stable_dwell_s"] == pytest.approx(dwell / 750, abs=1e-12, rel=0)
        assert last["x"] == pytest.approx(x_m, abs=1e-8, rel=0)
        assert math.degrees(last["theta"]) == pytest.approx(theta_deg, abs=1e-6, rel=0)
