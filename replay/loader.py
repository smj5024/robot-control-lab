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


def load_episodes_text(path: Path) -> str:
    """Read and validate a local JSONL episodes file and return its raw UTF-8 text."""
    text = path.read_text(encoding="utf-8")
    parse_episodes_jsonl(text)
    return text
