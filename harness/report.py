"""Descriptive results for complete, paired evaluation runs."""

import math
from statistics import mean

STATUSES = ("success", "failure", "timeout")
METRICS = ("tracking_error", "control_effort", "recovery_time")


def _label(value: object, field: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{field} must be a non-empty string")
    return value


def _seed(value: object, field: str) -> int:
    if type(value) is not int:
        raise ValueError(f"{field} must be an integer")
    return value


def _manifest_rows(manifest: dict, field: str) -> list[dict]:
    rows = manifest.get(field)
    if not isinstance(rows, list) or not rows or not all(isinstance(row, dict) for row in rows):
        raise ValueError(f"manifest.{field} must be a non-empty list of records")
    return rows


def _validate_metrics(metrics: object) -> None:
    if not isinstance(metrics, dict):
        raise ValueError("episode.metrics must be a record")
    for metric in METRICS:
        if metric not in metrics:
            raise ValueError(f"episode.metrics is missing {metric}")
        value = metrics[metric]
        if value is None:
            continue
        if type(value) not in (float, int) or value < 0:
            raise ValueError(f"{metric} must be a non-negative finite number or null")
        try:
            finite = math.isfinite(value)
        except OverflowError:
            finite = False
        if not finite:
            raise ValueError(f"{metric} must be a non-negative finite number or null")


def _observations(episodes: list[dict], metric: str) -> dict:
    values = [
        episode["metrics"][metric]
        for episode in episodes
        if episode["metrics"][metric] is not None
    ]
    return {
        "mean": mean(values) if values else None,
        "observed": len(values),
        "unobserved": len(episodes) - len(values),
    }


def _case_has_disturbance(case_row: dict | None, episode: dict) -> bool:
    if case_row is not None and isinstance(case_row.get("inputs"), list):
        return any(
            any(value != 0 for value in step.get("disturbance", ()))
            for step in case_row["inputs"]
            if isinstance(step, dict)
        )
    return any(
        any(value != 0 for value in step.get("disturbance", ()))
        for step in episode.get("trace", ())
        if isinstance(step, dict)
    )


def _recovery_events(
    episodes: list[dict],
    cases_by_key: dict[tuple[str, int], dict],
) -> dict:
    disturbed = 0
    recovered = 0
    unrecovered = 0
    no_event = 0
    for episode in episodes:
        key = (episode["scenario"], episode["seed"])
        has_event = _case_has_disturbance(cases_by_key.get(key), episode)
        observed = episode["metrics"]["recovery_time"] is not None
        if has_event:
            disturbed += 1
            if observed:
                recovered += 1
            else:
                unrecovered += 1
        else:
            no_event += 1
    return {
        "disturbed_episodes": disturbed,
        "recovered": recovered,
        "unrecovered": unrecovered,
        "no_event": no_event,
        "unrecovered_rate": (unrecovered / disturbed) if disturbed else None,
    }


def _controller_row(
    scenario: str,
    controller: dict,
    episodes: list[dict],
    *,
    report_recovery_events: bool = False,
    cases_by_key: dict[tuple[str, int], dict] | None = None,
) -> dict:
    counts = {status: 0 for status in STATUSES}
    for episode in episodes:
        counts[episode["status"]] += 1
    successes = [episode for episode in episodes if episode["status"] == "success"]
    result = {
        "scenario": scenario,
        "controller_id": controller["id"],
        "family": controller["family"],
        "training_seed": controller["training_seed"],
        "revision": controller["revision"],
        "episodes": len(episodes),
        "status_counts": counts,
        "stability_rate": counts["success"] / len(episodes),
        "tracking_error": _observations(successes, "tracking_error"),
        "control_effort": _observations(successes, "control_effort"),
        "recovery_time": _observations(episodes, "recovery_time"),
    }
    if report_recovery_events:
        result["recovery_events"] = _recovery_events(episodes, cases_by_key or {})
    if "method" in controller:
        result["method"] = controller["method"]
    return result


def _paired_row(
    scenario: str,
    baseline_id: str,
    candidate_id: str,
    by_id: dict[str, list[dict]],
    roles: tuple[str, str],
) -> dict:
    # Both lists are assembled in the same manifest evaluation-seed order.
    baseline_role, candidate_role = roles
    baseline_only, candidate_only = f"{baseline_role}_only", f"{candidate_role}_only"
    names = {
        (True, True): "both_success",
        (True, False): baseline_only,
        (False, True): candidate_only,
        (False, False): "neither_success",
    }
    counts = dict.fromkeys(names.values(), 0)
    differences: dict[str, list[float]] = {metric: [] for metric in METRICS}
    for baseline, candidate in zip(by_id[baseline_id], by_id[candidate_id], strict=True):
        outcomes = baseline["status"] == "success", candidate["status"] == "success"
        counts[names[outcomes]] += 1
        for metric in METRICS:
            if metric != "recovery_time" and not all(outcomes):
                continue
            baseline_value = baseline["metrics"][metric]
            candidate_value = candidate["metrics"][metric]
            if baseline_value is not None and candidate_value is not None:
                differences[metric].append(candidate_value - baseline_value)
    total = len(by_id[baseline_id])
    direction = f"{candidate_role}_minus_{baseline_role}"
    return {
        "scenario": scenario,
        f"{baseline_role}_id": baseline_id,
        f"{candidate_role}_id": candidate_id,
        "pairs": total,
        "paired_counts": counts,
        f"paired_metric_differences_{direction}": {
            metric: {
                "mean": mean(values) if values else None,
                "observed_pairs": len(values),
                "total_pairs": total,
            }
            for metric, values in differences.items()
        },
        f"stability_rate_difference_{direction}": (
            counts[candidate_only] - counts[baseline_only]
        )
        / total,
    }


def index_manifest(manifest: dict) -> tuple[dict[str, list[int]], dict[str, dict]]:
    """Validate the evaluation cases and controller records, preserving manifest order."""
    if not isinstance(manifest, dict):
        raise ValueError("expected a manifest record")
    cases = set()
    scenario_seeds: dict[str, list[int]] = {}
    for row in _manifest_rows(manifest, "cases"):
        scenario = _label(row.get("scenario"), "case.scenario")
        seed = _seed(row.get("seed"), "case.seed")
        if (scenario, seed) in cases:
            raise ValueError(f"duplicate manifest case {(scenario, seed)!r}")
        cases.add((scenario, seed))
        scenario_seeds.setdefault(scenario, []).append(seed)

    controllers = {}
    for row in _manifest_rows(manifest, "controllers"):
        controller_id = _label(row.get("id"), "controller.id")
        if controller_id in controllers:
            raise ValueError(f"duplicate controller {controller_id!r}")
        if row.get("family") not in ("rl", "traditional"):
            raise ValueError(f"unknown family for controller {controller_id!r}")
        _label(row.get("revision"), "controller.revision")
        if row["family"] == "rl":
            _seed(row.get("training_seed"), "RL training_seed")
        elif "training_seed" not in row or row["training_seed"] is not None:
            raise ValueError("traditional controller training_seed must be null")
        controllers[controller_id] = row

    protocol = manifest.get("protocol", {})
    if not isinstance(protocol, dict):
        raise ValueError("expected a protocol record")
    if "controller_pair" in protocol:
        pair = protocol["controller_pair"]
        if not isinstance(pair, dict) or set(pair) != {"baseline", "candidate"}:
            raise ValueError("controller_pair must specify exactly baseline and candidate")
        for role, value in pair.items():
            controller_id = _label(value, f"controller_pair.{role}")
            if (
                controller_id not in controllers
                or controllers[controller_id]["family"] != "traditional"
            ):
                raise ValueError(
                    f"controller_pair.{role} must name a registered traditional controller"
                )
        if pair["baseline"] == pair["candidate"]:
            raise ValueError("controller_pair requires two different controllers")
    return scenario_seeds, controllers


def summarize(manifest: dict, episodes: list[dict]) -> dict:
    """Require one result per registered controller and case, then compare within each scenario."""
    scenario_seeds, controllers = index_manifest(manifest)
    if not isinstance(episodes, list):
        raise ValueError("expected a list of episodes")
    cases = {(scenario, seed) for scenario, seeds in scenario_seeds.items() for seed in seeds}

    indexed = {}
    for episode in episodes:
        if not isinstance(episode, dict):
            raise ValueError("episode must be a record")
        scenario = _label(episode.get("scenario"), "episode.scenario")
        seed = _seed(episode.get("seed"), "episode.seed")
        controller_id = _label(episode.get("controller_id"), "episode.controller_id")
        key = scenario, seed, controller_id
        if (scenario, seed) not in cases or controller_id not in controllers:
            raise ValueError(f"episode outside the manifest {key!r}")
        if key in indexed:
            raise ValueError(f"duplicate episode {key!r}")
        if episode.get("status") not in STATUSES:
            raise ValueError(f"unknown status for episode {key!r}")
        _label(episode.get("reason"), "episode.reason")
        if not isinstance(episode.get("trace"), list):
            raise ValueError("episode.trace must be a list")
        _validate_metrics(episode.get("metrics"))
        indexed[key] = episode

    controller_rows = []
    paired_rows = []
    controller_comparisons = []
    protocol = manifest.get("protocol", {})
    pair = protocol.get("controller_pair")
    report_events = bool(protocol.get("report_recovery_events", False))
    cases_by_key = {(row["scenario"], row["seed"]): row for row in manifest["cases"]}
    for scenario, seeds in scenario_seeds.items():
        by_id = {}
        for controller_id, controller in controllers.items():
            try:
                by_id[controller_id] = [
                    indexed[scenario, seed, controller_id] for seed in seeds
                ]
            except KeyError as exc:
                raise ValueError(f"missing episode {exc.args[0]!r}") from exc
            controller_rows.append(
                _controller_row(
                    scenario,
                    controller,
                    by_id[controller_id],
                    report_recovery_events=report_events,
                    cases_by_key=cases_by_key,
                )
            )
        traditional_ids = [
            key for key, row in controllers.items() if row["family"] == "traditional"
        ]
        rl_ids = [key for key, row in controllers.items() if row["family"] == "rl"]
        for traditional in traditional_ids:
            for rl in rl_ids:
                paired_rows.append(
                    _paired_row(scenario, traditional, rl, by_id, ("traditional", "rl"))
                )
        if pair is not None:
            controller_comparisons.append(
                _paired_row(
                    scenario,
                    pair["baseline"],
                    pair["candidate"],
                    by_id,
                    ("baseline", "candidate"),
                )
            )

    metric_scope = {
        "stability_rate": "Successes divided by all registered episodes, including failures and timeouts.",
        "tracking_error": "Mean of observed episode values among successful episodes only.",
        "control_effort": "Mean of observed episode values among successful episodes only.",
        "recovery_time": "Mean among observed recoveries across all statuses. Unobserved times are counted separately.",
        "paired_metric_differences_rl_minus_traditional": (
            "Mean of within-case differences for matching scenario and evaluation seed. "
            "Tracking error and control effort require two successful episodes with observed values. "
            "Recovery time requires two observed recoveries, regardless of final status."
        ),
    }
    if report_events:
        metric_scope["recovery_events"] = (
            "Separates episodes with no disturbance event from disturbed episodes that "
            "recovered or remained unrecovered by episode end."
        )
    report = {
        "metric_scope": metric_scope,
        "by_controller": controller_rows,
        "paired_comparisons": paired_rows,
    }
    if pair is not None:
        report["controller_comparisons"] = controller_comparisons
    return report
