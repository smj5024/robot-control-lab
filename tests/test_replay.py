"""Regression tests for the PID vs LQR cart-pole trajectory replay viewer."""

from __future__ import annotations

import json
import math
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import urlopen

import pytest

from replay import (
    DEFAULT_RELATIVE_EPISODES,
    load_episodes_text,
    pair_episodes,
    parse_episodes_jsonl,
    resolve_default_episodes_path,
    start_replay_server,
)
from replay.__main__ import main as replay_cli_main


def _make_episode(
    *,
    scenario: str,
    seed: int,
    controller_id: str,
    initial_theta_deg: float,
    trace: list[dict[str, object]],
    status: str,
    reason: str,
) -> dict[str, object]:
    return {
        "scenario": scenario,
        "seed": seed,
        "controller_id": controller_id,
        "dt": 1.0 / 15.0,
        "action_limits": [-10.0, 10.0],
        "observation_fields": ["x", "v", "theta", "omega"],
        "initial_state": {
            "time_s": 0.0,
            "x": 0.0,
            "v": 0.0,
            "theta": math.radians(initial_theta_deg),
            "omega": 0.0,
        },
        "trace": trace,
        "status": status,
        "reason": reason,
        "metrics": {"tracking_error": 0.1, "control_effort": 1.0, "recovery_time": None},
    }


def _sample_jsonl() -> str:
    records = [
        _make_episode(
            scenario="tilt-45deg",
            seed=0,
            controller_id="pid",
            initial_theta_deg=45.0,
            trace=[
                {
                    "step": 0,
                    "requested_action": 34.793,
                    "applied_action": 10.0,
                    "state_after": {
                        "time_s": 0.7293333333333333,
                        "x": 2.406723506852793,
                        "v": 6.5987354218627425,
                        "theta": math.radians(72.15719422061788),
                        "omega": 2.2665552335467223,
                    },
                }
            ],
            status="failure",
            reason="cart_out_of_bounds",
        ),
        _make_episode(
            scenario="tilt-45deg",
            seed=0,
            controller_id="lqr",
            initial_theta_deg=45.0,
            trace=[
                {
                    "step": 0,
                    "requested_action": 31.187,
                    "applied_action": 10.0,
                    "state_after": {
                        "time_s": 0.7293333333333333,
                        "x": 2.406723506852793,
                        "v": 6.5987354218627425,
                        "theta": math.radians(72.15719422061788),
                        "omega": 2.2665552335467223,
                    },
                }
            ],
            status="failure",
            reason="cart_out_of_bounds",
        ),
        _make_episode(
            scenario="tilt-05deg",
            seed=0,
            controller_id="lqr",
            initial_theta_deg=5.0,
            trace=[
                {
                    "step": 0,
                    "requested_action": 3.465,
                    "applied_action": 3.465,
                    "state_after": {
                        "time_s": 6.0,
                        "x": 0.00189,
                        "v": -0.00209,
                        "theta": math.radians(0.0143),
                        "omega": -0.00027,
                    },
                }
            ],
            status="success",
            reason="stable_at_horizon",
        ),
        _make_episode(
            scenario="tilt-05deg",
            seed=0,
            controller_id="pid",
            initial_theta_deg=5.0,
            trace=[
                {
                    "step": 0,
                    "requested_action": 3.866,
                    "applied_action": 3.866,
                    "state_after": {
                        "time_s": 6.0,
                        "x": -0.00477,
                        "v": 0.00027,
                        "theta": math.radians(0.0035),
                        "omega": -0.00003,
                    },
                }
            ],
            status="success",
            reason="stable_at_horizon",
        ),
        _make_episode(
            scenario="tilt-05deg",
            seed=1,
            controller_id="lqr",
            initial_theta_deg=5.0,
            trace=[],
            status="timeout",
            reason="step_limit",
        ),
    ]
    return "\n".join(json.dumps(row) for row in records) + "\n"


def test_parse_and_pair_episodes_orders_scenarios_and_separates_seeds() -> None:
    episodes = parse_episodes_jsonl(_sample_jsonl())
    pairs = pair_episodes(episodes)
    assert [(p["scenario"], p["seed"]) for p in pairs] == [
        ("tilt-05deg", 0),
        ("tilt-05deg", 1),
        ("tilt-45deg", 0),
    ]

    tilt5 = pairs[0]
    assert set(tilt5["controllers"]) == {"lqr", "pid"}
    assert tilt5["controllers"]["lqr"]["status"] == "success"
    assert tilt5["controllers"]["pid"]["saturated_steps"] == 0
    assert math.isclose(tilt5["controllers"]["lqr"]["initial_theta_deg"], 5.0, rel_tol=1e-9)

    tilt45 = pairs[2]
    assert math.isclose(tilt45["duration_s"], 0.7293333333333333, rel_tol=1e-12)
    assert tilt45["controllers"]["lqr"]["saturated_steps"] == 1
    assert tilt45["controllers"]["pid"]["saturated_steps"] == 1
    assert math.isclose(tilt45["controllers"]["lqr"]["final_x_m"], 2.406723506852793)
    assert math.isclose(tilt45["controllers"]["pid"]["final_x_m"], 2.406723506852793)


@pytest.mark.parametrize(
    ("bad_text", "match"),
    [
        ("", "no episode records"),
        ("{bad json\n", "invalid JSON"),
        (json.dumps({"scenario": "tilt-05deg"}) + "\n", "missing required field"),
        (
            json.dumps(
                _make_episode(
                    scenario="tilt-05deg",
                    seed=0,
                    controller_id="lqr",
                    initial_theta_deg=5.0,
                    trace=[
                        {
                            "step": 0,
                            "requested_action": 1.0,
                            "applied_action": 1.0,
                            "state_after": {
                                "time_s": 0.2,
                                "x": 0.0,
                                "v": 0.0,
                                "theta": 0.0,
                                "omega": 0.0,
                            },
                        },
                        {
                            "step": 1,
                            "requested_action": 1.0,
                            "applied_action": 1.0,
                            "state_after": {
                                "time_s": 0.1,
                                "x": 0.0,
                                "v": 0.0,
                                "theta": 0.0,
                                "omega": 0.0,
                            },
                        },
                    ],
                    status="success",
                    reason="stable_at_horizon",
                )
            )
            + "\n",
            "decreased",
        ),
    ],
)
def test_parse_episodes_rejects_malformed_inputs(bad_text: str, match: str) -> None:
    with pytest.raises(ValueError, match=match):
        parse_episodes_jsonl(bad_text)


def test_pair_episodes_rejects_duplicate_controller_in_same_pair() -> None:
    row = _make_episode(
        scenario="tilt-05deg",
        seed=0,
        controller_id="pid",
        initial_theta_deg=5.0,
        trace=[],
        status="success",
        reason="stable_at_horizon",
    )
    with pytest.raises(ValueError, match="Duplicate controller"):
        pair_episodes([row, row])


def test_resolve_default_episodes_path_finds_main_repo_from_linked_worktree(
    tmp_path: Path,
) -> None:
    main_repo = tmp_path / "main_repo"
    worktree_dir = tmp_path / "linked_worktree"
    git_common = main_repo / ".git"
    wt_gitdir = git_common / "worktrees" / "linked_worktree"
    wt_gitdir.mkdir(parents=True)
    worktree_dir.mkdir(parents=True)

    (wt_gitdir / "commondir").write_text("../..\n", encoding="utf-8")
    (worktree_dir / ".git").write_text(f"gitdir: {wt_gitdir}\n", encoding="utf-8")

    episodes_file = main_repo / DEFAULT_RELATIVE_EPISODES
    episodes_file.parent.mkdir(parents=True)
    episodes_file.write_text(_sample_jsonl(), encoding="utf-8")

    resolved = resolve_default_episodes_path(worktree_dir)
    assert resolved == episodes_file.resolve()


def test_replay_server_serves_static_assets_meta_and_raw_jsonl(tmp_path: Path) -> None:
    episodes_file = tmp_path / "episodes.jsonl"
    raw_text = _sample_jsonl()
    episodes_file.write_text(raw_text, encoding="utf-8")

    handle = start_replay_server(port=0, episodes_path=episodes_file)
    try:
        with urlopen(handle.url) as resp:
            assert resp.status == 200
            html = resp.read().decode("utf-8")
            assert "倒立摆 PID 与 LQR 轨迹回放" in html
            assert 'id="jsonl-file-input"' in html

        for asset in ("styles.css", "parser.js", "renderer.js", "app.js"):
            with urlopen(f"{handle.url}{asset}") as resp:
                assert resp.status == 200
                assert len(resp.read()) > 100

        with urlopen(f"{handle.url}api/meta") as resp:
            meta = json.loads(resp.read().decode("utf-8"))
            assert meta["has_default_episodes"] is True
            assert meta["episode_count"] == 5
            assert len(meta["pairs"]) == 3

        with urlopen(f"{handle.url}api/default-episodes") as resp:
            assert resp.read().decode("utf-8") == raw_text
            assert Path(resp.headers["X-Episodes-Source"]) == episodes_file.resolve()

        with pytest.raises(HTTPError) as exc_info:
            urlopen(f"{handle.url}../loader.py")
        assert exc_info.value.code == 404
    finally:
        handle.close()


def test_replay_server_without_default_episodes_allows_local_file_selection() -> None:
    handle = start_replay_server(port=0, episodes_path=None)
    try:
        with urlopen(f"{handle.url}api/meta") as resp:
            meta = json.loads(resp.read().decode("utf-8"))
            assert meta["has_default_episodes"] is False
            assert meta["episode_count"] == 0

        with pytest.raises(HTTPError) as exc_info:
            urlopen(f"{handle.url}api/default-episodes")
        assert exc_info.value.code == 404
    finally:
        handle.close()


def test_cli_returns_error_for_missing_episodes_file(tmp_path: Path) -> None:
    missing = tmp_path / "does-not-exist.jsonl"
    assert replay_cli_main(["--episodes", str(missing), "--no-browser"]) == 1


def test_real_recorded_pid_lqr_episodes_match_acceptance_criteria() -> None:
    episodes_path = resolve_default_episodes_path()
    if episodes_path is None:
        pytest.skip("Recorded runs/cartpole-pid-lqr-20261129/episodes.jsonl not present.")

    raw = load_episodes_text(episodes_path)
    episodes = parse_episodes_jsonl(raw)
    assert len(episodes) == 8

    pairs = {pair["scenario"]: pair for pair in pair_episodes(episodes)}
    assert list(pairs) == ["tilt-05deg", "tilt-15deg", "tilt-30deg", "tilt-45deg"]

    for scenario in ("tilt-05deg", "tilt-15deg"):
        assert pairs[scenario]["controllers"]["lqr"]["status"] == "success"
        assert pairs[scenario]["controllers"]["pid"]["status"] == "success"
        assert math.isclose(pairs[scenario]["duration_s"], 6.0, abs_tol=1e-9)

    assert pairs["tilt-30deg"]["controllers"]["lqr"]["status"] == "timeout"
    assert pairs["tilt-30deg"]["controllers"]["pid"]["status"] == "timeout"
    assert math.isclose(pairs["tilt-30deg"]["duration_s"], 6.0, abs_tol=1e-9)

    by_key = {(ep["scenario"], ep["controller_id"]): ep for ep in episodes}
    lqr45 = by_key[("tilt-45deg", "lqr")]
    pid45 = by_key[("tilt-45deg", "pid")]
    assert lqr45["status"] == "failure" and lqr45["reason"] == "cart_out_of_bounds"
    assert pid45["status"] == "failure" and pid45["reason"] == "cart_out_of_bounds"
    assert len(lqr45["trace"]) == 11
    assert len(pid45["trace"]) == 11

    for step_lqr, step_pid in zip(lqr45["trace"], pid45["trace"], strict=True):
        assert step_lqr["requested_action"] != step_pid["requested_action"]
        assert step_lqr["applied_action"] == 10.0
        assert step_pid["applied_action"] == 10.0
        for field in ("time_s", "x", "v", "theta", "omega"):
            assert step_lqr["state_after"][field] == step_pid["state_after"][field]

    last_lqr = lqr45["trace"][-1]["state_after"]
    last_pid = pid45["trace"][-1]["state_after"]
    assert math.isclose(last_lqr["time_s"], 0.7293333333333333, abs_tol=1e-9)
    assert math.isclose(last_pid["time_s"], 0.7293333333333333, abs_tol=1e-9)
    assert math.isclose(last_lqr["x"], 2.406723506852793, abs_tol=1e-5)
    assert math.isclose(last_pid["x"], 2.406723506852793, abs_tol=1e-5)
