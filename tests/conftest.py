"""为回放测试提供独立生成的轨迹，本机有原件时同时保留旧档兼容检查。"""

from pathlib import Path

import pytest

from harness.cartpole_comparison import run_cartpole_comparison
from harness.cartpole_lqr import run_cartpole_lqr
from replay.loader import resolve_default_episodes_path


@pytest.fixture(scope="session")
def lesson_path(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """返回教学轨迹路径。无本机旧档时用临时目录工厂重建四组配对实验。"""
    archive = resolve_default_episodes_path()
    if archive is not None:
        return archive
    run = tmp_path_factory.mktemp("lesson") / "paired"
    run_cartpole_lqr(run, compare_pid=True)
    return run / "episodes.jsonl"


@pytest.fixture(scope="session")
def comparison_path(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """返回对照轨迹路径。无旧档时用临时目录工厂从冻结权重重建 120 回合。"""
    root = Path(__file__).resolve().parents[1]
    archive = root / "runs" / "cartpole-comparison-v1" / "episodes.jsonl"
    if archive.is_file():
        return archive
    run = tmp_path_factory.mktemp("comparison") / "formal"
    run_cartpole_comparison(run)
    return run / "episodes.jsonl"
