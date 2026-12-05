"""Run a paired evaluation and verify its saved records."""

from __future__ import annotations

import hashlib
import json
import platform
from collections.abc import Callable, Mapping, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Literal

from .report import index_manifest, summarize
from .runner import Benchmark, Case, Policy, run_episode

_RECORD_FILES = ("manifest.json", "episodes.jsonl", "summary.json")


@dataclass(frozen=True)
class Controller:
    """A frozen controller configuration or policy snapshot and a fresh-instance factory."""

    id: str
    family: Literal["traditional", "rl"]
    revision: str
    training_seed: int | None
    build: Callable[[], Policy]
    method: str | None = None


def _json(value: Any) -> str:
    return json.dumps(value, ensure_ascii=False, allow_nan=False, sort_keys=True)


def _digest(path: Path) -> str:
    hasher = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(65536), b""):
            hasher.update(block)
    return hasher.hexdigest()


def _check_design(manifest: dict[str, Any]) -> None:
    if manifest["schema_version"] != 1:
        raise ValueError("unsupported run schema")
    purpose = manifest["purpose"]
    if purpose not in ("smoke", "development", "comparison"):
        raise ValueError("unknown run purpose")

    scenario_seeds, by_id = index_manifest(manifest)
    protocol = manifest["protocol"]
    if (
        not isinstance(protocol, dict)
        or not isinstance(protocol.get("id"), str)
        or not protocol["id"].strip()
    ):
        raise ValueError("identify the benchmark protocol")
    if purpose == "comparison":
        needed = (
            "revision",
            "task",
            "observation",
            "action",
            "termination",
            "metrics",
            "review",
        )
        if any(not isinstance(protocol.get(k), str) or not protocol[k].strip() for k in needed):
            raise ValueError("formal comparisons need a frozen protocol and review reference")
        methods: dict[str, set[int]] = {}
        for controller in by_id.values():
            if controller["family"] == "rl":
                method = controller["method"]
                if not isinstance(method, str) or not method.strip():
                    raise ValueError("identify the RL training method")
                seeds = methods.setdefault(method, set())
                if controller["training_seed"] in seeds:
                    raise ValueError(f"duplicate training seed for method {method}")
                seeds.add(controller["training_seed"])
        baseline = any(c["family"] == "traditional" for c in by_id.values())
        if not baseline or not methods or any(len(seeds) < 2 for seeds in methods.values()):
            raise ValueError(
                "formal comparisons need a baseline and multiple RL training seeds"
            )
        development = manifest["development_cases"]
        if not development:
            raise ValueError("declare development cases before formal comparison")
        for case in development:
            key = (case["scenario"], case["seed"])
            if not isinstance(key[0], str) or not key[0].strip() or type(key[1]) is not int:
                raise ValueError("invalid development case")
            if key[1] in scenario_seeds.get(key[0], ()):
                raise ValueError(f"development and evaluation cases overlap at {key}")


def _check_case_inputs(manifest: dict[str, Any], episodes: list[dict[str, Any]]) -> None:
    cases = {(c["scenario"], c["seed"]): c for c in manifest["cases"]}
    settings = {}
    for episode in episodes:
        key = (episode["scenario"], episode["seed"])
        case = cases[key]
        conditions = (
            episode["initial_state"],
            episode["dt"],
            episode["action_limits"],
            episode["observation_fields"],
        )
        if settings.setdefault(key, conditions) != conditions:
            raise ValueError(
                "initial state or controller interface differs within a paired case"
            )
        trace = episode["trace"]
        if len(trace) > len(case["inputs"]):
            raise ValueError("episode exceeds frozen input schedule")
        if episode["status"] == "timeout" and len(trace) != len(case["inputs"]):
            raise ValueError("timeout before the end of the input schedule")
        for index, row in enumerate(trace):
            requested = row["requested_action"]
            applied = row["applied_action"]
            if set(row["observation"]) != set(episode["observation_fields"]):
                raise ValueError("observation differs from the registered interface")
            if requested is None:
                if (
                    applied is not None
                    or row["state_after"] is not None
                    or index != len(trace) - 1
                    or episode["status"] != "failure"
                ):
                    raise ValueError("invalid unexecuted control step")
            else:
                low, high = episode["action_limits"]
                if applied != min(high, max(low, requested)) or row["state_after"] is None:
                    raise ValueError("applied action differs from the actuator contract")
            planned = case["inputs"][index]
            if (
                row["step"] != index
                or list(row["disturbance"]) != list(planned["disturbance"])
                or list(row["noise"]) != list(planned["noise"])
            ):
                raise ValueError("recorded inputs differ from the frozen schedule")


def run_study(
    output: Path,
    *,
    purpose: Literal["smoke", "development", "comparison"],
    protocol: Mapping[str, Any],
    benchmark_factory: Callable[[], Benchmark],
    controllers: Sequence[Controller],
    cases: Sequence[Case],
    development_cases: Sequence[tuple[str, int]] = (),
) -> dict[str, Any]:
    """Evaluate each snapshot once per case and complete a new local run directory."""
    # The JSON round trip takes a snapshot and rejects non-finite configuration values.
    manifest = json.loads(
        _json(
            {
                "schema_version": 1,
                "purpose": purpose,
                "protocol": dict(protocol),
                "runtime": {
                    "python": platform.python_version(),
                    "platform": platform.platform(),
                },
                "development_cases": [{"scenario": s, "seed": n} for s, n in development_cases],
                "cases": [asdict(case) for case in cases],
                "controllers": [
                    {
                        "id": c.id,
                        "family": c.family,
                        "training_seed": c.training_seed,
                        "revision": c.revision,
                        "method": c.method,
                    }
                    for c in controllers
                ],
            }
        )
    )
    _check_design(manifest)
    output.mkdir(parents=True, exist_ok=False)
    (output / "manifest.json").write_text(_json(manifest) + "\n", encoding="utf-8")
    episodes = []
    with (output / "episodes.jsonl").open("x", encoding="utf-8") as log:
        for case in cases:
            for controller in controllers:
                episode = run_episode(benchmark_factory, controller.build, case)
                episode["controller_id"] = controller.id
                log.write(_json(episode) + "\n")
                log.flush()
                episodes.append(episode)
    _check_case_inputs(manifest, episodes)
    summary = summarize(manifest, episodes)
    (output / "summary.json").write_text(_json(summary) + "\n", encoding="utf-8")
    checksums = {name: _digest(output / name) for name in _RECORD_FILES}
    (output / "checksums.json").write_text(_json(checksums) + "\n", encoding="utf-8")
    return summary


def verify(output: Path) -> dict[str, Any]:
    """Verify completeness, file hashes, paired schedules and the recomputed summary."""
    checksums = json.loads((output / "checksums.json").read_text(encoding="utf-8"))
    if not isinstance(checksums, dict) or set(checksums) != set(_RECORD_FILES):
        raise ValueError("invalid run completion record")
    for name in _RECORD_FILES:
        if _digest(output / name) != checksums[name]:
            raise ValueError(f"checksum mismatch for {name}")
    manifest = json.loads((output / "manifest.json").read_text(encoding="utf-8"))
    _check_design(manifest)
    with (output / "episodes.jsonl").open(encoding="utf-8") as log:
        episodes = [json.loads(line) for line in log]
    result = summarize(manifest, episodes)
    _check_case_inputs(manifest, episodes)
    if _json(result) != _json(
        json.loads((output / "summary.json").read_text(encoding="utf-8"))
    ):
        raise ValueError("stored summary differs from recomputation")
    return result
