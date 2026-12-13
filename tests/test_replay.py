"""Regression tests for the PID vs LQR cart-pole trajectory replay viewer."""

from __future__ import annotations

import json
import math
from pathlib import Path
from urllib.error import HTTPError
from urllib.parse import unquote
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
    """把工况名、种子、控制器、初始角度、轨迹和结局组成测试回合字典。"""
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
        "metrics": {
            "tracking_error": 0.1,
            "control_effort": 1.0,
            "recovery_time": None,
        },
    }


def _sample_jsonl() -> str:
    """构造包含多个种子和控制器的 JSONL 测试文本。"""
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
    """验证回合按工况排序，并按种子正确分组。"""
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
    assert math.isclose(
        tilt5["controllers"]["lqr"]["initial_theta_deg"], 5.0, rel_tol=1e-9
    )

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
    """用输入文本 bad_text 和预期提示 match 验证损坏轨迹被拒绝。"""
    with pytest.raises(ValueError, match=match):
        parse_episodes_jsonl(bad_text)


def test_pair_episodes_rejects_duplicate_controller_in_same_pair() -> None:
    """检查同一组内出现重复控制器时能否报错。"""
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
    """在临时目录模拟关联工作树，验证能够找到主目录轨迹。"""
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
    """在临时目录启动服务，检查资源、信息和原始轨迹。"""
    episodes_file = tmp_path / "episodes.jsonl"
    raw_text = _sample_jsonl()
    episodes_file.write_text(raw_text, encoding="utf-8")

    handle = start_replay_server(port=0, episodes_path=episodes_file)
    try:
        with urlopen(handle.url) as resp:
            assert resp.status == 200
            html = resp.read().decode("utf-8")
            assert "倒立摆轨迹对比回放" in html
            assert 'id="jsonl-file-input"' in html
            assert 'id="controller-a-select"' in html
            assert 'id="controller-b-select"' in html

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
            assert resp.headers["X-Episodes-Source-Encoding"] == "utf-8-percent"
            assert (
                Path(unquote(resp.headers["X-Episodes-Source"]))
                == episodes_file.resolve()
            )

        with pytest.raises(HTTPError) as exc_info:
            urlopen(f"{handle.url}../loader.py")
        assert exc_info.value.code == 404
    finally:
        handle.close()


def test_replay_server_handles_non_ascii_chinese_path_header(tmp_path: Path) -> None:
    """使用临时目录检查响应头中中文路径的编码。"""
    chinese_dir = tmp_path / "中文实验目录"
    chinese_dir.mkdir(parents=True)
    episodes_file = chinese_dir / "倒立摆轨迹.jsonl"
    raw_text = _sample_jsonl()
    episodes_file.write_text(raw_text, encoding="utf-8")

    handle = start_replay_server(port=0, episodes_path=episodes_file)
    try:
        with urlopen(f"{handle.url}api/default-episodes") as resp:
            assert resp.status == 200
            assert resp.read().decode("utf-8") == raw_text
            assert resp.headers["X-Episodes-Source-Encoding"] == "utf-8-percent"
            decoded = unquote(resp.headers["X-Episodes-Source"])
            assert Path(decoded) == episodes_file.resolve()

        with urlopen(f"{handle.url}api/meta") as resp:
            meta = json.loads(resp.read().decode("utf-8"))
            assert meta["has_default_episodes"] is True
            assert Path(meta["default_source"]) == episodes_file.resolve()
    finally:
        handle.close()


def test_replay_frontend_avoids_innerhtml_injection_and_supports_multi_controller_pairs() -> (
    None
):
    """检查网页使用纯文本呈现输入，并能选择不同算法。"""
    app_js = (
        Path(__file__).resolve().parent.parent / "replay" / "static" / "app.js"
    ).read_text(encoding="utf-8")
    assert ".innerHTML" not in app_js

    # Also verify backend pairs arbitrary controller sets including multiple RL snapshots.
    multi = [
        _make_episode(
            scenario="<img src=x onerror=alert(1)>",
            seed=1001,
            controller_id=cid,
            initial_theta_deg=4.0,
            trace=[],
            status="success",
            reason="stable_at_horizon",
        )
        for cid in ("lqr", "pid", "ppo-seed11", "ppo-seed22", "ppo-seed33")
    ]
    pairs = pair_episodes(
        parse_episodes_jsonl("\n".join(json.dumps(r) for r in multi) + "\n")
    )
    assert len(pairs) == 1
    assert set(pairs[0]["controllers"]) == {
        "lqr",
        "pid",
        "ppo-seed11",
        "ppo-seed22",
        "ppo-seed33",
    }


def test_replay_server_without_default_episodes_allows_local_file_selection() -> None:
    """检查没有默认轨迹时仍可选择本地文件。"""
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
    """用临时路径检查文件缺失时的命令行退出码。"""
    missing = tmp_path / "does-not-exist.jsonl"
    assert replay_cli_main(["--episodes", str(missing), "--no-browser"]) == 1


def test_replay_overlap_diagnostics_aligns_unequal_fractional_last_step_and_freezes() -> (
    None
):
    """检查不同结束时间、末帧保持和公共区间的误差。"""
    from replay.loader import compute_overlap_diagnostics, sample_episode_at_time

    # Episode A runs two full 15 Hz intervals (0 -> 0.066667 -> 0.133333 s) linearly in x, theta.
    # Episode B terminates mid-interval at t = 0.033333 s (half a control step) with the exact
    # midpoint state of A. Index-based comparison would falsely compare t=0.066667 vs t=0.033333.
    dt = 1.0 / 15.0
    ep_a = _make_episode(
        scenario="unequal-partial",
        seed=1,
        controller_id="lqr",
        initial_theta_deg=0.0,
        trace=[
            {
                "step": 0,
                "requested_action": 5.0,
                "applied_action": 5.0,
                "state_after": {
                    "time_s": dt,
                    "x": 1.0,
                    "v": 15.0,
                    "theta": math.radians(20.0),
                    "omega": 1.0,
                },
            },
            {
                "step": 1,
                "requested_action": 5.0,
                "applied_action": 5.0,
                "state_after": {
                    "time_s": 2 * dt,
                    "x": 2.0,
                    "v": 15.0,
                    "theta": math.radians(40.0),
                    "omega": 1.0,
                },
            },
        ],
        status="timeout",
        reason="step_limit",
    )
    ep_b = _make_episode(
        scenario="unequal-partial",
        seed=1,
        controller_id="ppo-seed22",
        initial_theta_deg=0.0,
        trace=[
            {
                "step": 0,
                "requested_action": 5.0,
                "applied_action": 5.0,
                "state_after": {
                    "time_s": 0.5 * dt,
                    "x": 0.5,
                    "v": 15.0,
                    "theta": math.radians(10.0),
                    "omega": 1.0,
                },
            }
        ],
        status="failure",
        reason="pole_out_of_bounds",
    )

    diag = compute_overlap_diagnostics(ep_a, ep_b)
    diag_swapped = compute_overlap_diagnostics(ep_b, ep_a)
    assert diag == diag_swapped
    assert diag["unequal_duration"] is True
    assert diag["overlap_end_s"] == pytest.approx(0.5 * dt, abs=1e-12)
    assert diag["overlap_keyframe_count"] == 2
    assert diag["max_abs_dx"] == pytest.approx(0.0, abs=1e-12)
    assert diag["max_abs_dtheta_deg"] == pytest.approx(0.0, abs=1e-12)

    # After ep_b terminates at 0.5 * dt, sampling at later times must stay frozen (no extrapolation).
    frozen = sample_episode_at_time(ep_b, 2 * dt)
    assert frozen["ended"] is True
    assert frozen["time_s"] == pytest.approx(0.5 * dt, abs=1e-12)
    assert frozen["x"] == pytest.approx(0.5, abs=1e-12)
    assert math.degrees(frozen["theta"]) == pytest.approx(10.0, abs=1e-12)

    # Confirm frontend parser/renderer/app guard shared-window comparisons and frozen display.
    static_dir = Path(__file__).resolve().parent.parent / "replay" / "static"
    parser_js = (static_dir / "parser.js").read_text(encoding="utf-8")
    renderer_js = (static_dir / "renderer.js").read_text(encoding="utf-8")
    app_js = (static_dir / "app.js").read_text(encoding="utf-8")
    assert "overlapEnd_s" in parser_js
    assert "buildUnionTimeline([epA, epB])" in parser_js
    assert "sampleEpisodeAtTime(epA, t)" in parser_js
    assert "超出共同观测时段" in renderer_js
    assert "drawFrozenBadge" in renderer_js
    assert "冻结（不外推）" in app_js


def test_archived_comparison_large_tilt_seed1005_swap_symmetry_if_present() -> None:
    """有归档时检查交换左右控制器后诊断结果的一致性。"""
    from replay.loader import compute_overlap_diagnostics, sample_episode_at_time

    comp_path = (
        Path(__file__).resolve().parent.parent
        / "runs"
        / "cartpole-comparison-v1"
        / "episodes.jsonl"
    )
    if not comp_path.is_file():
        pytest.skip("runs/cartpole-comparison-v1/episodes.jsonl not present.")

    episodes = parse_episodes_jsonl(load_episodes_text(comp_path))
    by_cid = {
        ep["controller_id"]: ep
        for ep in episodes
        if ep["scenario"] == "large-tilt" and ep["seed"] == 1005
    }
    p11, p22 = by_cid["ppo-seed11"], by_cid["ppo-seed22"]

    d_11_22 = compute_overlap_diagnostics(p11, p22)
    d_22_11 = compute_overlap_diagnostics(p22, p11)
    assert d_11_22 == d_22_11
    assert d_11_22["unequal_duration"] is True
    assert d_11_22["overlap_end_s"] == pytest.approx(2.5813333333333333, abs=1e-9)
    assert d_11_22["overlap_keyframe_count"] == 40
    assert d_11_22["max_abs_dx"] == pytest.approx(1.6807436, abs=1e-6)
    assert d_11_22["max_abs_dtheta_deg"] == pytest.approx(89.847287, abs=1e-5)

    # At t = 4.0 s and t = 6.0 s, ppo-seed22 remains strictly frozen on its 2.581333 s final frame
    # while ppo-seed11 advances to 6.0 s.
    for query_t in (4.0, 6.0):
        s22 = sample_episode_at_time(p22, query_t)
        assert s22["ended"] is True
        assert s22["time_s"] == pytest.approx(2.5813333333333333, abs=1e-9)
        assert s22["x"] == pytest.approx(1.4631083, abs=1e-6)
        assert math.degrees(s22["theta"]) == pytest.approx(90.118185, abs=1e-5)

    s11_end = sample_episode_at_time(p11, 6.0)
    assert s11_end["ended"] is True
    assert s11_end["time_s"] == pytest.approx(6.0, abs=1e-12)
    assert s11_end["x"] == pytest.approx(-0.0068418, abs=1e-6)
    assert math.degrees(s11_end["theta"]) == pytest.approx(-0.024548, abs=1e-5)


def test_js_debug_api_resolves_lqr_and_pid_samples_by_controller_identity() -> None:
    """通过浏览器脚本接口复核 PID 和 LQR 的身份与读数。"""
    import shutil
    import subprocess

    static_dir = Path(__file__).resolve().parent.parent / "replay" / "static"
    app_js = (static_dir / "app.js").read_text(encoding="utf-8")
    assert "resolveSelectedControllerSamples(" in app_js
    assert "lqrSample: pair ? sampleEpisodeAtTime(pair.epA" not in app_js
    assert "pidSample: pair ? sampleEpisodeAtTime(pair.epB" not in app_js

    node = shutil.which("node")
    if node is None:
        pytest.skip("node executable not available for JS module regression")

    app_uri = (static_dir / "app.js").resolve().as_uri()
    comp_path = (
        Path(__file__).resolve().parent.parent
        / "runs"
        / "cartpole-comparison-v1"
        / "episodes.jsonl"
    )
    comp_json = json.dumps(str(comp_path)) if comp_path.is_file() else "null"

    script = f"""
import assert from "node:assert/strict";
import fs from "node:fs";

const tCrit = 2.5813333333333333;
const mkEp = (cid, xVal, tEnd = 0.2) => ({{
  scenario: "large-tilt",
  seed: 1005,
  controller_id: cid,
  dt: 1 / 15,
  action_limits: [-10, 10],
  observation_fields: ["x", "v", "theta", "omega"],
  initial_state: {{ time_s: 0, x: 0, v: 0, theta: 0.4, omega: 0 }},
  trace: tEnd > tCrit + 1e-9
    ? [
        {{
          step: 0,
          requested_action: 1.0,
          applied_action: 1.0,
          state_after: {{ time_s: tCrit, x: xVal, v: 0, theta: 0.1, omega: 0 }},
        }},
        {{
          step: 1,
          requested_action: 0.5,
          applied_action: 0.5,
          state_after: {{ time_s: tEnd, x: xVal * 0.5, v: 0, theta: 0.02, omega: 0 }},
        }},
      ]
    : [
        {{
          step: 0,
          requested_action: 1.0,
          applied_action: 1.0,
          state_after: {{ time_s: tEnd, x: xVal, v: 0, theta: 0.1, omega: 0 }},
        }},
      ],
  status: "success",
  reason: "stable_at_horizon",
  metrics: {{ tracking_error: 0.1, control_effort: 1.0, recovery_time: null }},
}});

const compPath = {comp_json};
const rawJsonl = compPath
  ? fs.readFileSync(compPath, "utf8")
  : [
      mkEp("lqr", 0.11, 6.0),
      mkEp("pid", -0.22, 6.0),
      mkEp("ppo-seed11", -0.217635303, 6.0),
      mkEp("ppo-seed22", 1.463108299, 2.5813333333333333),
    ].map((row) => JSON.stringify(row)).join("\\n") + "\\n";

const makeCtx = () => new Proxy({{}}, {{
  get: (_, prop) => {{
    if (prop === "canvas") return {{ width: 900, height: 330 }};
    if (prop === "measureText") return () => ({{ width: 40 }});
    if (prop === "getTransform") return () => ({{ a: 1 }});
    return () => {{}};
  }},
}});

class FakeElement {{
  constructor(tag = "div", id = "") {{
    this.tagName = tag.toUpperCase();
    this.id = id;
    this.children = [];
    this.listeners = new Map();
    this.dataset = {{}};
    this.attributes = {{}};
    this.value = "";
    this.checked = true;
    this.hidden = false;
    this.disabled = false;
    this.textContent = "";
    this.title = "";
    this.className = "";
    this.width = 900;
    this.height = 330;
    const classes = new Set();
    this.classList = {{
      add: (c) => classes.add(c),
      remove: (c) => classes.delete(c),
      toggle: (c, force) => (force === undefined ? (classes.has(c) ? classes.delete(c) : classes.add(c)) : (force ? classes.add(c) : classes.delete(c))),
      contains: (c) => classes.has(c),
    }};
  }}
  addEventListener(type, fn) {{
    if (!this.listeners.has(type)) this.listeners.set(type, []);
    this.listeners.get(type).push(fn);
  }}
  dispatch(type, ev = {{}}) {{
    const event = {{ target: this, preventDefault: () => {{}}, ...ev }};
    for (const fn of this.listeners.get(type) || []) fn(event);
  }}
  appendChild(child) {{
    if (child && child._isFragment) {{
      for (const c of child.children) this.children.push(c);
    }} else {{
      this.children.push(child);
    }}
    return child;
  }}
  append(...nodes) {{
    for (const n of nodes) this.appendChild(n);
  }}
  replaceChildren(...nodes) {{
    this.children = [];
    this.append(...nodes);
  }}
  setAttribute(k, v) {{
    this.attributes[k] = String(v);
  }}
  getBoundingClientRect() {{
    return {{ left: 0, top: 0, width: 900, height: 330 }};
  }}
  getContext() {{
    return makeCtx();
  }}
  setPointerCapture() {{}}
  releasePointerCapture() {{}}
}}

const elements = new Map();
const getOrCreate = (id) => {{
  if (!elements.has(id)) {{
    const tag = id.includes("canvas") || id.startsWith("chart-") ? "canvas"
      : id.includes("select") ? "select"
      : id.includes("slider") || id.includes("input") || id.includes("toggle") ? "input"
      : "div";
    elements.set(id, new FakeElement(tag, id));
  }}
  return elements.get(id);
}};

globalThis.window = {{
  location: {{ protocol: "http:" }},
  devicePixelRatio: 1,
  addEventListener: () => {{}},
}};
globalThis.document = {{
  title: "",
  getElementById: (id) => getOrCreate(id),
  querySelectorAll: () => [],
  createElement: (tag) => new FakeElement(tag),
  createTextNode: (text) => ({{ textContent: String(text) }}),
  createDocumentFragment: () => ({{ _isFragment: true, children: [], appendChild(c) {{ this.children.push(c); }} }}),
}};
globalThis.requestAnimationFrame = () => 1;
globalThis.cancelAnimationFrame = () => {{}};
globalThis.fetch = async () => ({{
  ok: true,
  headers: {{
    get: (name) => name === "X-Episodes-Source" ? encodeURIComponent("comparison/episodes.jsonl")
      : name === "X-Episodes-Source-Encoding" ? "utf-8-percent" : null,
  }},
  text: async () => rawJsonl,
}});

await import({json.dumps(app_uri)});
await new Promise((resolve) => setTimeout(resolve, 20));

const scenarioBtns = getOrCreate("scenario-buttons");
const seedSel = getOrCreate("seed-select");
const selA = getOrCreate("controller-a-select");
const selB = getOrCreate("controller-b-select");
const tableBody = getOrCreate("frame-table-body");

// Select large-tilt & seed=1005
seedSel.value = "1005";
seedSel.dispatch("change");
const largeTiltBtn = scenarioBtns.children.find((b) => b.dataset.scenario === "large-tilt");
assert.ok(largeTiltBtn, "large-tilt scenario button not found");
largeTiltBtn.dispatch("click");

const selectPair = (a, b) => {{
  if (selA.value !== a) {{
    selA.value = a;
    selA.dispatch("change");
  }}
  if (selB.value !== b) {{
    selB.value = b;
    selB.dispatch("change");
  }}
}};

const jumpToTime = (targetS) => {{
  const row = tableBody.children.find((r) => Math.abs(Number(r.dataset.time) - targetS) < 1e-5);
  assert.ok(row, `keyframe row for ${{targetS}} not found`);
  row.dispatch("click");
}};

// 1. PPO-22 / PPO-11: both legacy fields must be null; sampleA/sampleB preserve left/right order
selectPair("ppo-seed22", "ppo-seed11");
jumpToTime(tCrit);
const st22_11 = window.__cartpoleReplay.getState();
assert.equal(st22_11.controllerAId, "ppo-seed22");
assert.equal(st22_11.controllerBId, "ppo-seed11");
assert.equal(st22_11.lqrSample, null);
assert.equal(st22_11.pidSample, null);
assert.ok(Math.abs(st22_11.sampleA.x - 1.463108299) < 1e-6);
assert.ok(Math.abs(st22_11.sampleB.x - (-0.217635303)) < 1e-6);

// 2. Swapped PPO-11 / PPO-22: both legacy fields still null; sampleA/sampleB swap cleanly
selectPair("ppo-seed11", "ppo-seed22");
jumpToTime(tCrit);
const st11_22 = window.__cartpoleReplay.getState();
assert.equal(st11_22.controllerAId, "ppo-seed11");
assert.equal(st11_22.controllerBId, "ppo-seed22");
assert.equal(st11_22.lqrSample, null);
assert.equal(st11_22.pidSample, null);
assert.ok(Math.abs(st11_22.sampleA.x - (-0.217635303)) < 1e-6);
assert.ok(Math.abs(st11_22.sampleB.x - 1.463108299) < 1e-6);

// 3. Reversed classic controllers: PID (left) / LQR (right)
selectPair("pid", "lqr");
const stPidLqr = window.__cartpoleReplay.getState();
assert.equal(stPidLqr.controllerAId, "pid");
assert.equal(stPidLqr.controllerBId, "lqr");
assert.notEqual(stPidLqr.lqrSample, null);
assert.notEqual(stPidLqr.pidSample, null);
assert.equal(stPidLqr.sampleA.x, stPidLqr.pidSample.x);
assert.equal(stPidLqr.sampleB.x, stPidLqr.lqrSample.x);
assert.notEqual(stPidLqr.lqrSample.x, stPidLqr.pidSample.x);
const lqrRefX = stPidLqr.lqrSample.x;
const pidRefX = stPidLqr.pidSample.x;

// 4. Single classic LQR in either slot (left or right)
selectPair("lqr", "ppo-seed22");
jumpToTime(tCrit);
const stLqrLeft = window.__cartpoleReplay.getState();
assert.equal(stLqrLeft.pidSample, null);
assert.equal(stLqrLeft.lqrSample.x, stLqrLeft.sampleA.x);
assert.ok(Math.abs(stLqrLeft.lqrSample.x - lqrRefX) < 1e-9);

selectPair("ppo-seed22", "lqr");
jumpToTime(tCrit);
const stLqrRight = window.__cartpoleReplay.getState();
assert.equal(stLqrRight.pidSample, null);
assert.equal(stLqrRight.lqrSample.x, stLqrRight.sampleB.x);
assert.ok(Math.abs(stLqrRight.lqrSample.x - lqrRefX) < 1e-9);

// 5. Single classic PID in either slot (left or right)
selectPair("pid", "ppo-seed11");
const slider = getOrCreate("timeline-slider");
slider.value = String(Math.round((tCrit / 6.0) * 10000));
slider.dispatch("input");
const stPidLeft = window.__cartpoleReplay.getState();
assert.equal(stPidLeft.lqrSample, null);
assert.equal(stPidLeft.pidSample.x, stPidLeft.sampleA.x);

selectPair("ppo-seed11", "pid");
const stPidRight = window.__cartpoleReplay.getState();
assert.equal(stPidRight.lqrSample, null);
assert.equal(stPidRight.pidSample.x, stPidRight.sampleB.x);
assert.ok(Math.abs(stPidRight.pidSample.x - stPidLeft.pidSample.x) < 1e-12);
assert.ok(Math.abs(stPidLeft.pidSample.x - pidRefX) < 5e-3);

console.log(JSON.stringify({{
  ok: true,
  tCrit,
  ppo22_11: {{ a: st22_11.sampleA.x, b: st22_11.sampleB.x, lqr: st22_11.lqrSample, pid: st22_11.pidSample }},
  ppo11_22: {{ a: st11_22.sampleA.x, b: st11_22.sampleB.x, lqr: st11_22.lqrSample, pid: st11_22.pidSample }},
  pid_lqr: {{ a: stPidLqr.sampleA.x, b: stPidLqr.sampleB.x, lqr: stPidLqr.lqrSample.x, pid: stPidLqr.pidSample.x }},
  lqr_left: {{ lqr: stLqrLeft.lqrSample.x, pid: stLqrLeft.pidSample }},
  lqr_right: {{ lqr: stLqrRight.lqrSample.x, pid: stLqrRight.pidSample }},
  pid_left: {{ lqr: stPidLeft.lqrSample, pid: stPidLeft.pidSample.x }},
  pid_right: {{ lqr: stPidRight.lqrSample, pid: stPidRight.pidSample.x }},
}}));
"""
    proc = subprocess.run(
        [node, "--input-type=module", "-e", script],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"Node JS app.js regression failed: {proc.stderr}"
    payload = json.loads(proc.stdout.strip().splitlines()[-1])
    assert payload["ok"] is True


def test_real_recorded_pid_lqr_episodes_match_acceptance_criteria() -> None:
    """使用已存轨迹检查 PID 和 LQR 的教学验收条件。"""
    episodes_path = resolve_default_episodes_path()
    if episodes_path is None:
        pytest.skip(
            "Recorded runs/cartpole-pid-lqr-20261129/episodes.jsonl not present."
        )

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
