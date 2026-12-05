"""Independent audit of a frozen cart-pole study, using only the Python standard library."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
from statistics import mean

FIELDS = ("x", "v", "theta", "omega")
LIMITS = (0.02, 0.05, math.radians(1), math.radians(5))
DWELL = 375
RATE, SUBSTEPS, HORIZON = 750, 50, 4500
METRICS = ("tracking_error", "control_effort", "recovery_time")
STATUSES = ("success", "failure", "timeout")
ABS_TOL, REL_TOL = 2e-10, 2e-10


def require(ok, message):
    if not ok:
        raise ValueError(message)


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def approx(actual, expected, label):
    if expected is None:
        require(actual is None, f"{label}: expected null, got {actual}")
    else:
        require(
            finite(actual) and math.isclose(actual, expected, rel_tol=REL_TOL, abs_tol=ABS_TOL),
            f"{label}: expected {expected!r}, got {actual!r}",
        )


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def rhs(state, total_force):
    # Eliminate the cart acceleration from the coupled mass matrix before solving for it.
    _, speed, angle, spin = state
    s, c = math.sin(angle), math.cos(angle)
    cart_and_rod, mass_arm = 1.1, 0.05
    pivot_inertia = 0.1 * (1.0**2) / 3
    coupling = mass_arm * c
    rhs_x = total_force + mass_arm * s * spin**2
    spin_accel = (mass_arm * 9.8 * s - coupling * rhs_x / cart_and_rod) / (
        pivot_inertia - coupling * coupling / cart_and_rod
    )
    cart_accel = (rhs_x - coupling * spin_accel) / cart_and_rod
    return speed, cart_accel, spin, spin_accel


def increment(state, derivative, dt):
    return tuple(s + dt * d for s, d in zip(state, derivative, strict=True))


def rk_step(state, force):
    dt = 1.0 / RATE
    a = rhs(state, force)
    b = rhs(increment(state, a, dt / 2), force)
    c = rhs(increment(state, b, dt / 2), force)
    d = rhs(increment(state, c, dt), force)
    return tuple(
        x + dt * (i + 2 * j + 2 * k + n) / 6
        for x, i, j, k, n in zip(state, a, b, c, d, strict=True)
    )


def bounds(state):
    if abs(state[0]) > 2.4:
        return "cart_out_of_bounds"
    if abs(state[2]) > math.pi / 2:
        return "pole_out_of_bounds"
    return None


def external(row):
    offsets = row["disturbance"]
    require(
        isinstance(offsets, list) and len(offsets) <= 1 and all(map(finite, offsets)),
        "expected at most one external horizontal force (N)",
    )
    return offsets[0] if offsets else 0.0


def snapshot(snap, state, steps, dwell, angle_sum, effort, tag):
    for field, value in zip(FIELDS, state, strict=True):
        approx(snap[field], value, f"{tag}.{field}")
    for field, value in (
        ("physics_steps", steps),
        ("time_s", steps / RATE),
        ("stable_dwell_s", dwell / RATE),
        ("angle_sq_sum", angle_sum),
        ("force_sq_integral", effort),
    ):
        approx(snap[field], value, f"{tag}.{field}")


def check_episode(ep, case, label):
    dt = 1 / 15
    approx(ep["dt"], dt, f"{label} dt")
    require(
        ep["action_limits"] == [-10, 10] and tuple(ep["observation_fields"]) == FIELDS,
        f"{label} invalid action limits or fields",
    )
    schedule, trace = case["inputs"], ep["trace"]
    require(len(schedule) == HORIZON // SUBSTEPS, f"{label} invalid evaluation horizon")
    forced = [i for i, step in enumerate(schedule) if external(step) != 0]
    if forced:
        require(
            forced == list(range(forced[0], forced[-1] + 1)), f"{label} multiple pulse windows"
        )
    pulse_end = (forced[-1] + 1) * SUBSTEPS if forced else None
    state = tuple(map(float, case["initial_state"]))
    require(
        len(state) == 4 and all(map(math.isfinite, state)), f"{label} invalid initial state"
    )
    steps, dwell, recovery_dwell = 0, 0, 0
    recovery, terminal_reason = None, bounds(state)
    angle_sum, effort = 0.0, 0.0
    snapshot(ep["initial_state"], state, steps, dwell, angle_sum, effort, f"{label} initial")
    require(len(trace) <= len(schedule), f"{label} overlong trace")
    for i, row in enumerate(trace):
        tag = f"{label} step {i}"
        require(terminal_reason is None and steps < HORIZON, f"{tag} logged after termination")
        require(
            i == row["step"]
            and row["noise"] == schedule[i]["noise"]
            and row["disturbance"] == schedule[i]["disturbance"],
            f"{tag} schedule mismatch",
        )
        noise = row["noise"] or [0.0] * 4
        require(
            len(noise) == 4 and set(row["observation"]) == set(FIELDS),
            f"{tag} bad observation fields",
        )
        for key, true, delta in zip(FIELDS, state, noise, strict=True):
            approx(row["observation"][key], true + delta, f"{tag} observation {key}")
        request = row["requested_action"]
        require(finite(request), f"{tag} policy failed or returned nonfinite action")
        applied = min(10.0, max(-10.0, request))
        approx(row["applied_action"], applied, f"{tag} actuator")
        total_force = applied + external(schedule[i])
        for _ in range(SUBSTEPS):
            state = rk_step(state, total_force)
            steps += 1
            angle_sum += state[2] ** 2
            effort += applied**2 / RATE
            stable = all(abs(x) <= lim for x, lim in zip(state, LIMITS, strict=True))
            dwell = dwell + 1 if stable else 0
            if pulse_end is not None and steps > pulse_end:
                recovery_dwell = recovery_dwell + 1 if stable else 0
                if recovery_dwell == DWELL and recovery is None:
                    recovery = (steps - pulse_end) / RATE
            terminal_reason = bounds(state)
            if terminal_reason is not None or steps == HORIZON:
                break
        after = row["state_after"]
        snapshot(after, state, steps, dwell, angle_sum, effort, tag)
        # Reset only after a verified endpoint. This conditions local truncation on the logged
        # state and avoids exponential open-loop growth of rounding error over a 6 s rollout.
        state = tuple(after[f] for f in FIELDS)
    if terminal_reason:
        status, reason = "failure", terminal_reason
    else:
        require(steps == HORIZON, f"{label} premature stop")
        status, reason = (
            ("success", "stable_at_horizon") if dwell >= DWELL else ("timeout", "step_limit")
        )
    require(
        (status, reason) == (ep["status"], ep["reason"]), f"{label} outcome {status}/{reason}"
    )
    metrics = dict(
        tracking_error=math.sqrt(angle_sum / steps) if steps else None,
        control_effort=effort,
        recovery_time=recovery,
    )
    for key, value in metrics.items():
        approx(ep["metrics"][key], value, f"{label} {key}")
    if not forced:
        pulse_status = "not_planned"
    elif steps <= forced[0] * SUBSTEPS:
        pulse_status = "ended_before_pulse"
    elif recovery is None:
        pulse_status = "unrecovered"
    else:
        pulse_status = "recovered"
    return dict(
        status=status,
        reason=reason,
        physics_steps=steps,
        control_steps=len(trace),
        recovery_status=pulse_status,
        **metrics,
    )


def metric_samples(values):
    xs = [x for x in values if x is not None]
    return {
        "mean": mean(xs) if xs else None,
        "observed": len(xs),
        "unobserved": len(values) - len(xs),
    }


def compare_summary(got, expected, path):
    if isinstance(expected, dict):
        for key in expected:
            require(key in got, f"{path}: missing {key}")
            compare_summary(got[key], expected[key], f"{path}.{key}")
    elif isinstance(expected, (float, int)) or expected is None:
        approx(got, expected, path)
    else:
        require(got == expected, f"{path}: expected {expected!r}, got {got!r}")


def validate(run):
    files = {
        name: digest(run / name) for name in ("episodes.jsonl", "summary.json", "manifest.json")
    }
    require(read(run / "checksums.json") == files, "checksum mismatch")
    manifest, summary = read(run / "manifest.json"), read(run / "summary.json")
    cases = {(c["scenario"], c["seed"]): c for c in manifest["cases"]}
    require(len(cases) == len(manifest["cases"]), "duplicate case in manifest")
    controllers = {c["id"]: c for c in manifest["controllers"]}
    require(
        len(controllers) == len(manifest["controllers"]), "duplicate controller in manifest"
    )
    data = {}
    with (run / "episodes.jsonl").open(encoding="utf-8") as source:
        for line in source:
            e = json.loads(line)
            key = e["scenario"], e["seed"], e["controller_id"]
            require(
                key[:2] in cases and key[2] in controllers and key not in data,
                f"unexpected record {key}",
            )
            data[key] = check_episode(e, cases[key[:2]], str(key))
    require(
        set(data) == {(*case, c) for case in cases for c in controllers},
        "missing registered episode",
    )
    by_scenario, paired = [], []
    summary_rows = {(r["scenario"], r["controller_id"]): r for r in summary["by_controller"]}
    require(len(summary_rows) == len(summary["by_controller"]), "duplicate summary row")
    expected_rows = {(s, c) for s, _ in cases for c in controllers}
    require(set(summary_rows) == expected_rows, "missing or unexpected summary rows")
    trad = [c for c in controllers if controllers[c]["family"] == "traditional"]
    learned = [c for c in controllers if controllers[c]["family"] == "rl"]
    pairs = [(t, r, "traditional", "rl") for t in trad for r in learned]
    if "controller_pair" in manifest["protocol"]:
        p = manifest["protocol"]["controller_pair"]
        pairs.append((p["baseline"], p["candidate"], "baseline", "candidate"))
    raw_pairs = {}
    for key, roles in (
        ("controller_comparisons", ("baseline", "candidate")),
        ("paired_comparisons", ("traditional", "rl")),
    ):
        for raw in summary.get(key, []):
            base, other = roles
            k = raw["scenario"], raw[base + "_id"], raw[other + "_id"]
            require(k not in raw_pairs, f"duplicate comparison {k}")
            raw_pairs[k] = raw
    expected_pairs = set()
    for scenario in dict.fromkeys(s for s, _ in cases):
        seeds = [n for s, n in cases if s == scenario]
        for c in controllers:
            results = [data[scenario, n, c] for n in seeds]
            counts = {s: sum(r["status"] == s for r in results) for s in STATUSES}
            row = {
                "scenario": scenario,
                "controller_id": c,
                "episodes": len(seeds),
                "status_counts": counts,
                "stability_rate": counts["success"] / len(seeds),
            }
            for m in METRICS:
                row[m] = metric_samples(
                    [r[m] for r in results if m == "recovery_time" or r["status"] == "success"]
                )
            compare_summary(summary_rows[scenario, c], row, str((scenario, c)))
            row["recovery_counts"] = {
                s: sum(r["recovery_status"] == s for r in results)
                for s in ("not_planned", "ended_before_pulse", "recovered", "unrecovered")
            }
            by_scenario.append(row)
        for base, cand, b, a in pairs:
            k = scenario, base, cand
            expected_pairs.add(k)
            require(k in raw_pairs, f"missing paired comparison {k}")
            direction = f"{a}_minus_{b}"
            joint = {"both_success": 0, f"{b}_only": 0, f"{a}_only": 0, "neither_success": 0}
            diffs = {m: [] for m in METRICS}
            for n in seeds:
                left, right = data[scenario, n, base], data[scenario, n, cand]
                both = left["status"] == right["status"] == "success"
                outcome = (
                    "both_success"
                    if both
                    else f"{b}_only"
                    if left["status"] == "success"
                    else (f"{a}_only" if right["status"] == "success" else "neither_success")
                )
                joint[outcome] += 1
                for m in METRICS:
                    if (
                        (both or m == "recovery_time")
                        and left[m] is not None
                        and right[m] is not None
                    ):
                        diffs[m].append(right[m] - left[m])
            row = {
                "scenario": scenario,
                f"{b}_id": base,
                f"{a}_id": cand,
                "pairs": len(seeds),
                "paired_counts": joint,
                f"stability_rate_difference_{direction}": (
                    joint[f"{a}_only"] - joint[f"{b}_only"]
                )
                / len(seeds),
                f"paired_metric_differences_{direction}": {
                    m: {
                        "mean": mean(v) if v else None,
                        "observed_pairs": len(v),
                        "total_pairs": len(seeds),
                    }
                    for m, v in diffs.items()
                },
            }
            compare_summary(raw_pairs[k], row, str(k))
            paired.append(row)
    require(set(raw_pairs) == expected_pairs, "unexpected paired comparisons")
    return {
        "auditor": "independent RK4 cart-pole trajectory and report oracle v1",
        "state_abs_tol": ABS_TOL,
        "state_rel_tol": REL_TOL,
        "simulator_imports": [],
        "input_sha256": files,
        "episodes": len(data),
        "control_steps": sum(ep["control_steps"] for ep in data.values()),
        "physics_steps": sum(ep["physics_steps"] for ep in data.values()),
        "result": "pass",
        "by_controller": by_scenario,
        "paired": paired,
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    verdict = validate(args.run)
    with args.out.open("x", encoding="utf-8") as f:
        json.dump(verdict, f, indent=2, ensure_ascii=False, allow_nan=False)
        f.write("\n")
    print(
        f"Verified {verdict['episodes']} episodes; {verdict['control_steps']} control steps; "
        f"{verdict['physics_steps']} independent RK4 steps. {args.out}"
    )


if __name__ == "__main__":
    main()
