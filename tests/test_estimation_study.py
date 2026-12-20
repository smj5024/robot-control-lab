"""验证状态估计开发组的配对、采样顺序、工况隔离与逐拍复算。"""

from pathlib import Path

import pytest

from harness import estimation_cases as cases
from harness import estimation_study as study
from harness import servo_cases
from harness.estimation_score import accuracy, terminal
from robot_control_lab.simulation import Sensor, Simulator
from robot_control_lab.study import encode

ZERO = (0.0,) * 4


def test_fresh_pairs() -> None:
    """无入参。检查初态和种子与旧组分离，每个初态完整覆盖六类开发条件。"""
    trials = cases.plan()
    assert trials == cases.plan()
    assert len({s.key for s in trials}) == len(trials) == 288
    states = {s.trial.plant.initial for s in trials}
    seeds = {s.trial.case.seed for s in trials}
    assert len(states) == len(seeds) == 48
    assert all(s.trial.case.split == "dev" for s in trials)
    for old in (*servo_cases.plan(), *servo_cases.plan(holdout=True)):
        assert old.plant.initial not in states
        assert old.case.seed not in seeds
    for block in range(24):
        samples = [s for s in trials if s.block == block]
        assert len(samples) == 12
        for side in (samples[:6], samples[6:]):
            assert [s.group for s in side] == list(cases.registration()["groups"])
            assert len({s.trial.plant.initial for s in side}) == 1
            assert len({s.trial.case.seed for s in side}) == 1
        first, second = samples[0].trial.plant, samples[6].trial.plant
        assert first.initial == tuple(-x for x in second.initial)
        assert samples[5].trial.case.pulse == -samples[11].trial.case.pulse


def test_fixed_policy(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """通过临时目录 tmp_path 和替换工具 monkeypatch 验证原参数被改动即中止。"""
    policy = cases.fixed_lqr()
    assert policy.gain == pytest.approx((-8.955110, -9.062318, -55.695530, -13.787849))
    fake = tmp_path / "changed.json"
    fake.write_bytes(cases.DEV.read_bytes() + b" ")
    monkeypatch.setattr(cases, "DEV", fake)
    with pytest.raises(ValueError, match="LQR 参数"):
        cases.fixed_lqr()


def test_same_draws() -> None:
    """无入参。消除摆杆噪声后，小车测量仍逐拍一致，三档共享同一标准化噪声。"""
    low, mid, high = [s.trial for s in cases.plan()[1:4]]
    sensors = [Sensor(t.plant.states, t.case) for t in (low, mid, high)]
    diagnostic = cases.IdealChannels(mid, (2, 3))
    for _ in range(90):
        a, b, c = [sensor.read(ZERO) for sensor in sensors]
        assert c == pytest.approx([2 * x for x in a])
        assert b == pytest.approx([1.5 * x for x in a])
        assert diagnostic.read(ZERO) == (*b[:2], 0.0, 0.0)


def test_same_input_and_timing() -> None:
    """无入参。让公共仿真器复走同一输入，检查首拍、外力时序和上拍限幅力。"""
    policy = cases.fixed_lqr()
    cfg = cases.registration()
    sample = cases.plan()[-1]
    ref = study.closed_loop(sample, policy, "truth", cfg["masks"])
    tape = study.replay(sample, ref, policy.gain, cfg["methods"])
    assert tape["state_before"][0] == sample.trial.plant.initial
    assert tape["estimates"]["raw"] == tape["measurement"]
    assert tape["estimates"]["raw"][0] != tape["state_before"][0]
    assert [i for i, t in enumerate(ref["trace"]) if t["pulse"]] == [30, 31, 32, 33]
    assert any(t["requested"] != t["applied"] for t in ref["trace"])
    assert all(x == 0 for x in tape["errors"]["truth"].values())

    for name in ("current", "kf", "ekf", "lowpass"):
        sim = Simulator(
            sample.trial.case,
            plant=sample.trial.plant,
            estimator=study.cart_filters.build_estimator(name),
        )
        obs, _ = sim.reset()
        for i, step in enumerate(ref["trace"]):
            assert obs == tape["estimates"][name][i]
            assert sim.measurement == tape["measurement"][i]
            assert sim.state == tape["state_before"][i]
            obs = sim.step(step["requested"]).observation

    with pytest.raises(ValueError, match="三档纯噪声"):
        study.closed_loop(sample, policy, "mute_v", cfg["masks"])


def test_error_and_tail() -> None:
    """无入参。力误差保留相消项，末窗用施力后真值，失败不按零误差处理。"""
    err = accuracy([ZERO], [(1.0, -2.0, 0.0, 0.0)], (2.0, 1.0, 0.0, 0.0))
    assert err["force_N"] == 0 and err["v_m_s"] == 2
    trace = [{"state_after": (0, 0.2, 0, 0)}]
    trace += [{"state_after": (0, 0.05, 0, 0)} for _ in range(8)]
    row = {"status": "success", "trace": trace}
    assert terminal(row)["outside"] == [False] * 4
    trace[-8] = {"state_after": (0, -0.051, 0, 0)}
    with pytest.raises(ValueError, match="矛盾"):
        terminal(row)
    assert terminal(dict(row, status="timeout"))["outside"] == [
        False,
        True,
        False,
        False,
    ]
    assert terminal(dict(row, status="failure"))["outside"] is None


def test_reproduce(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用 tmp_path 临时目录和 monkeypatch 缩小开发组，验证防覆盖与回放篡改检测。"""
    spec = cases.registration()
    spec["pairs"] = 1
    spec["groups"] = {"noise15": 0.0015}
    spec["bootstrap"]["draws"] = 30
    monkeypatch.setattr(cases, "registration", lambda: spec)
    monkeypatch.setattr(study, "registration", lambda: spec)
    folder = tmp_path / "test"
    first = study.run(folder)
    assert first == study.run(folder, verify=True)
    assert first["all"]["n"] == 2
    assert len(first["noise"]["closed"]) == 12
    assert first["noise"]["closed"]["truth"]["success"] == 2
    with pytest.raises(FileExistsError):
        study.run(folder)
    # 即使把错误记录的摘要一并换掉，逐拍复算也应发现差异。
    (folder / "replay.jsonl").write_bytes(b"{}\n")
    (folder / "checksums.json").write_text(
        encode(study._hashes(folder)), encoding="utf8"
    )
    with pytest.raises(ValueError, match="逐拍复算"):
        study.run(folder, verify=True)
