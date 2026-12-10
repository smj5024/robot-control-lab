"""Read, validate, and pair recorded cart-pole episodes without recomputing dynamics.

Coordinate and unit conventions follow the recorded JSONL schema:
- ``x``: cart position in meters (positive to the right).
- ``v``: cart velocity in m/s (positive to the right).
- ``theta``: pole angle in radians measured clockwise from upright (positive right).
- ``omega``: pole angular velocity in rad/s.
- ``requested_action`` / ``applied_action``: horizontal cart force in newtons for
  each control interval ``[t_prev, state_after.time_s]``.
"""

from __future__ import annotations

import json
import math
import re
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

DEFAULT_RELATIVE_EPISODES = Path("runs") / "cartpole-pid-lqr-20261129" / "episodes.jsonl"

_REQUIRED_EPISODE_FIELDS = (
    "scenario",
    "seed",
    "controller_id",
    "initial_state",
    "trace",
    "status",
    "reason",
)
_REQUIRED_STATE_FIELDS = ("x", "v", "theta", "omega")
_ANGLE_PATTERN = re.compile(r"tilt-(\d+(?:\.\d+)?)deg", re.IGNORECASE)


def _as_finite_float(value: Any, *, field_name: str, line_no: int) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"Line {line_no}: '{field_name}' must be a number.")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"Line {line_no}: '{field_name}' must be finite.")
    return result


def _validate_state_mapping(
    state: Any,
    *,
    field_name: str,
    line_no: int,
    require_time: bool,
) -> dict[str, float]:
    if not isinstance(state, Mapping):
        raise ValueError(f"Line {line_no}: '{field_name}' must be a JSON object.")
    parsed: dict[str, float] = {}
    for key in _REQUIRED_STATE_FIELDS:
        if key not in state:
            raise ValueError(f"Line {line_no}: '{field_name}.{key}' is required.")
        parsed[key] = _as_finite_float(
            state[key], field_name=f"{field_name}.{key}", line_no=line_no
        )
    if "time_s" in state:
        parsed["time_s"] = _as_finite_float(
            state["time_s"], field_name=f"{field_name}.time_s", line_no=line_no
        )
    elif require_time:
        raise ValueError(f"Line {line_no}: '{field_name}.time_s' is required.")
    else:
        parsed["time_s"] = 0.0
    return parsed


def parse_episodes_jsonl(text: str) -> list[dict[str, Any]]:
    """Parse and validate JSONL episode records without altering recorded trajectories.

    Raises:
        ValueError: If the text contains no records, invalid JSON, or missing
            required trajectory fields.
    """
    episodes: list[dict[str, Any]] = []
    for line_no, raw_line in enumerate(text.splitlines(), start=1):
        stripped = raw_line.strip()
        if not stripped:
            continue
        try:
            record = json.loads(stripped)
        except json.JSONDecodeError as exc:
            raise ValueError(f"Line {line_no}: invalid JSON ({exc.msg}).") from exc
        if not isinstance(record, dict):
            raise ValueError(f"Line {line_no}: episode record must be a JSON object.")
        for field in _REQUIRED_EPISODE_FIELDS:
            if field not in record:
                raise ValueError(f"Line {line_no}: missing required field '{field}'.")
        if not isinstance(record["scenario"], str) or not record["scenario"].strip():
            raise ValueError(f"Line {line_no}: 'scenario' must be a non-empty string.")
        if isinstance(record["seed"], bool) or not isinstance(record["seed"], int):
            raise ValueError(f"Line {line_no}: 'seed' must be an integer.")
        if not isinstance(record["controller_id"], str) or not record["controller_id"].strip():
            raise ValueError(f"Line {line_no}: 'controller_id' must be a non-empty string.")
        if not isinstance(record["status"], str) or not isinstance(record["reason"], str):
            raise ValueError(f"Line {line_no}: 'status' and 'reason' must be strings.")

        initial = _validate_state_mapping(
            record["initial_state"],
            field_name="initial_state",
            line_no=line_no,
            require_time=False,
        )
        trace = record["trace"]
        if not isinstance(trace, list):
            raise ValueError(f"Line {line_no}: 'trace' must be a list.")

        prev_time = initial["time_s"]
        for idx, step in enumerate(trace):
            if not isinstance(step, Mapping):
                raise ValueError(f"Line {line_no}: 'trace[{idx}]' must be an object.")
            if "requested_action" not in step or "applied_action" not in step:
                raise ValueError(
                    f"Line {line_no}: 'trace[{idx}]' requires requested_action and applied_action."
                )
            _as_finite_float(
                step["requested_action"],
                field_name=f"trace[{idx}].requested_action",
                line_no=line_no,
            )
            _as_finite_float(
                step["applied_action"],
                field_name=f"trace[{idx}].applied_action",
                line_no=line_no,
            )
            state_after = _validate_state_mapping(
                step.get("state_after"),
                field_name=f"trace[{idx}].state_after",
                line_no=line_no,
                require_time=True,
            )
            if state_after["time_s"] < prev_time:
                raise ValueError(
                    f"Line {line_no}: 'trace[{idx}].state_after.time_s' decreased "
                    f"from {prev_time} to {state_after['time_s']}."
                )
            prev_time = state_after["time_s"]

        episodes.append(record)

    if not episodes:
        raise ValueError("JSONL content contains no episode records.")
    return episodes


def _scenario_sort_key(scenario: str, seed: int) -> tuple[int, float, str, int]:
    match = _ANGLE_PATTERN.search(scenario)
    if match:
        return (0, float(match.group(1)), scenario, seed)
    return (1, 0.0, scenario, seed)


def _summarize_episode(episode: Mapping[str, Any]) -> dict[str, Any]:
    initial = episode["initial_state"]
    trace = episode["trace"]
    last_state = trace[-1]["state_after"] if trace else initial
    saturated_steps = sum(
        1 for step in trace if abs(step["requested_action"] - step["applied_action"]) > 1e-12
    )
    return {
        "controller_id": str(episode["controller_id"]),
        "status": str(episode["status"]),
        "reason": str(episode["reason"]),
        "trace_length": len(trace),
        "saturated_steps": saturated_steps,
        "start_time_s": float(initial.get("time_s", 0.0)),
        "end_time_s": float(last_state.get("time_s", 0.0)),
        "initial_theta_deg": math.degrees(float(initial["theta"])),
        "final_x_m": float(last_state["x"]),
        "final_theta_deg": math.degrees(float(last_state["theta"])),
    }


def pair_episodes(episodes: Sequence[Mapping[str, Any]]) -> list[dict[str, Any]]:
    """Group validated episodes by ``(scenario, seed)`` and index by ``controller_id``.

    Raises:
        ValueError: If duplicate ``(scenario, seed, controller_id)`` records exist.
    """
    grouped: dict[tuple[str, int], dict[str, Mapping[str, Any]]] = {}
    for episode in episodes:
        key = (str(episode["scenario"]), int(episode["seed"]))
        controller_id = str(episode["controller_id"])
        bucket = grouped.setdefault(key, {})
        if controller_id in bucket:
            raise ValueError(
                f"Duplicate controller '{controller_id}' for scenario='{key[0]}', seed={key[1]}."
            )
        bucket[controller_id] = episode

    pairs: list[dict[str, Any]] = []
    for scenario, seed in sorted(
        grouped, key=lambda item: _scenario_sort_key(item[0], item[1])
    ):
        controllers = grouped[(scenario, seed)]
        summaries = {cid: _summarize_episode(ep) for cid, ep in sorted(controllers.items())}
        duration_s = max((item["end_time_s"] for item in summaries.values()), default=0.0)
        pairs.append(
            {
                "scenario": scenario,
                "seed": seed,
                "duration_s": duration_s,
                "controllers": summaries,
            }
        )
    return pairs


def _find_git_main_repo_root(start: Path) -> Path | None:
    """Resolve the main repository root when ``start`` is inside a linked git worktree."""
    for candidate in (start, *start.parents):
        dot_git = candidate / ".git"
        if dot_git.is_dir():
            return candidate
        if dot_git.is_file():
            try:
                content = dot_git.read_text(encoding="utf-8").strip()
            except OSError:
                return None
            if not content.startswith("gitdir:"):
                return None
            raw_gitdir = content.split(":", 1)[1].strip()
            gitdir = Path(raw_gitdir)
            if not gitdir.is_absolute():
                gitdir = (candidate / gitdir).resolve()
            commondir_file = gitdir / "commondir"
            if commondir_file.is_file():
                try:
                    raw_common = commondir_file.read_text(encoding="utf-8").strip()
                except OSError:
                    return None
                common_git_dir = (gitdir / raw_common).resolve()
                return common_git_dir.parent
            if gitdir.parent.name == "worktrees":
                return gitdir.parent.parent.parent
            return gitdir.parent
    return None


def resolve_default_episodes_path(search_root: Path | None = None) -> Path | None:
    """Locate the default PID/LQR episodes JSONL in the current tree or main git worktree."""
    roots: list[Path] = []
    if search_root is not None:
        roots.append(search_root.resolve())
    else:
        roots.append(Path.cwd().resolve())
        roots.append(Path(__file__).resolve().parent.parent)

    checked: set[Path] = set()
    for root in roots:
        for base in (root, _find_git_main_repo_root(root)):
            if base is None:
                continue
            candidate = (base / DEFAULT_RELATIVE_EPISODES).resolve()
            if candidate in checked:
                continue
            checked.add(candidate)
            if candidate.is_file():
                return candidate
    return None


def sample_episode_at_time(episode: Mapping[str, Any], t: float) -> dict[str, Any]:
    """Sample a validated episode at time ``t`` using the same contract as ``parser.js``.

    - ``t <= t_0`` returns exact ``initial_state`` without an active interval.
    - ``t >= t_end`` freezes on the exact final recorded frame without extrapolation.
    - Inside ``(t_{k-1}, t_k]``, state blends linearly between recorded frames without
      recomputing dynamics while action holds the interval's recorded value.
    """
    init = episode["initial_state"]
    frames: list[dict[str, Any]] = [
        {
            "time_s": float(init.get("time_s", 0.0)),
            "x": float(init["x"]),
            "v": float(init["v"]),
            "theta": float(init["theta"]),
            "omega": float(init["omega"]),
            "requested_action": None,
            "applied_action": None,
            "is_initial": True,
        }
    ]
    for step in episode["trace"]:
        if step.get("state_after") is None:
            continue
        after = step["state_after"]
        frames.append(
            {
                "time_s": float(after["time_s"]),
                "x": float(after["x"]),
                "v": float(after["v"]),
                "theta": float(after["theta"]),
                "omega": float(after["omega"]),
                "requested_action": float(step["requested_action"]),
                "applied_action": float(step["applied_action"]),
                "is_initial": False,
            }
        )

    eps = 1e-9
    first = frames[0]
    last = frames[-1]
    if len(frames) == 1 or t <= first["time_s"] + eps:
        return {**first, "ended": len(frames) == 1, "interpolated": False}
    if t >= last["time_s"] - eps:
        return {**last, "ended": True, "interpolated": False}

    lo, hi = 1, len(frames) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if frames[mid]["time_s"] < t - eps:
            lo = mid + 1
        else:
            hi = mid
    prev_f, curr_f = frames[lo - 1], frames[lo]
    if abs(t - curr_f["time_s"]) <= eps or curr_f["time_s"] <= prev_f["time_s"]:
        return {**curr_f, "ended": lo == len(frames) - 1, "interpolated": False}

    alpha = max(0.0, min(1.0, (t - prev_f["time_s"]) / (curr_f["time_s"] - prev_f["time_s"])))

    def _lerp(a: float, b: float) -> float:
        return a if a == b else a + (b - a) * alpha

    return {
        "time_s": t,
        "x": _lerp(prev_f["x"], curr_f["x"]),
        "v": _lerp(prev_f["v"], curr_f["v"]),
        "theta": _lerp(prev_f["theta"], curr_f["theta"]),
        "omega": _lerp(prev_f["omega"], curr_f["omega"]),
        "requested_action": curr_f["requested_action"],
        "applied_action": curr_f["applied_action"],
        "is_initial": False,
        "ended": False,
        "interpolated": True,
    }


def compute_overlap_diagnostics(
    ep_a: Mapping[str, Any], ep_b: Mapping[str, Any]
) -> dict[str, Any]:
    """Compute timestamp-aligned max pose deltas over the shared observed window."""
    eps = 1e-9
    times_a = [float(ep_a["initial_state"].get("time_s", 0.0))] + [
        float(s["state_after"]["time_s"])
        for s in ep_a["trace"]
        if s.get("state_after") is not None
    ]
    times_b = [float(ep_b["initial_state"].get("time_s", 0.0))] + [
        float(s["state_after"]["time_s"])
        for s in ep_b["trace"]
        if s.get("state_after") is not None
    ]
    overlap_end_s = min(times_a[-1], times_b[-1])
    merged = sorted(t for t in (*times_a, *times_b) if t <= overlap_end_s + eps)
    overlap_times: list[float] = []
    for t in merged:
        if not overlap_times or abs(t - overlap_times[-1]) > eps:
            overlap_times.append(t)

    max_dx = 0.0
    max_dtheta_deg = 0.0
    for t in overlap_times:
        sa = sample_episode_at_time(ep_a, t)
        sb = sample_episode_at_time(ep_b, t)
        max_dx = max(max_dx, abs(sa["x"] - sb["x"]))
        max_dtheta_deg = max(max_dtheta_deg, abs(math.degrees(sa["theta"] - sb["theta"])))

    return {
        "overlap_end_s": overlap_end_s,
        "unequal_duration": abs(times_a[-1] - times_b[-1]) > eps,
        "overlap_keyframe_count": len(overlap_times),
        "max_abs_dx": max_dx,
        "max_abs_dtheta_deg": max_dtheta_deg,
    }


def load_episodes_text(path: Path) -> str:
    """Read and validate a local JSONL episodes file and return its raw UTF-8 text."""
    text = path.read_text(encoding="utf-8")
    parse_episodes_jsonl(text)
    return text
