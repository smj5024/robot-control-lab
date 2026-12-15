"""检查项目交接、中文文档及额度提醒。只显示当前项目需要的信息。"""

from __future__ import annotations

import argparse
import ast
import json
import re
import sqlite3
import subprocess
from hashlib import sha256
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STAGES = ("需求", "设计", "开发", "自测", "推送", "复验", "用户确认", "已合并")


def check_task(data: dict) -> None:
    """检查任务字典 data 的接手信息和职责，缺项或越级时抛出 ValueError。"""
    for field in (
        "id",
        "title",
        "scope",
        "next",
        "recovery",
        "checks",
        "base",
        "verified",
    ):
        if not data.get(field):
            raise ValueError(f"请补齐 {field}")
    if not isinstance(data.get("blockers"), list) or data.get("status") not in STAGES:
        raise ValueError("请登记问题列表和任务阶段")
    checks = data["checks"]
    if not isinstance(checks, list) or not all(
        isinstance(check, dict)
        and all(
            isinstance(check.get(key), str) and check[key].strip()
            for key in ("command", "result", "commit")
        )
        for check in checks
    ):
        raise ValueError("每项验证都要记录命令、结果及提交")
    for key in ("verified", "base"):
        if not re.fullmatch(r"[0-9a-f]{7,40}", str(data[key])):
            raise ValueError("请填写真实提交摘要")
    roles = data.get("roles")
    if not isinstance(roles, dict) or any(
        not isinstance(roles.get(k), str) for k in ("developer", "reviewer", "owner")
    ):
        raise ValueError("缺少开发、复验或合并确认角色")
    people = [roles[k].strip() for k in ("developer", "reviewer", "owner")]
    if not all(people) or len(set(people)) != 3:
        raise ValueError("开发、独立复验、合并确认应分别指定")
    stage = STAGES.index(data["status"])
    if stage >= STAGES.index("用户确认"):
        review = data.get("review") or {}
        if review.get("commit") != data["verified"] or not review.get("passed"):
            raise ValueError("需要对应版本的独立复验结论")
        if review.get("by") != roles["reviewer"]:
            raise ValueError("复验人不匹配")
    if stage == STAGES.index("已合并") and data.get("approved") != data["verified"]:
        raise ValueError("缺少产品负责人对该提交的确认")


def check_docs(path: Path) -> list[str]:
    """读取 Python 文件 path，返回缺中文说明的函数、方法和类的位置列表。"""
    tree = ast.parse(path.read_text(encoding="utf-8-sig"))
    issues = []
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            doc = ast.get_docstring(node) or ""
            if not re.search("[一-鿿]", doc):
                issues.append(f"{path}:{node.lineno} {node.name} 缺少中文说明")
    return issues


def quota_events(db: Path, account: str, reset: int, remaining: float) -> list[int]:
    """按本地数据库路径、账号别名、重置秒数和剩余百分比，返回首次到达的阈值。"""
    if (
        not account.strip()
        or type(reset) is not int
        or reset <= 0
        or type(remaining) not in (int, float)
        or not 0 <= remaining <= 100
    ):
        raise ValueError("额度未获取，暂不判断阈值")
    events = []
    with sqlite3.connect(db) as conn:
        conn.execute(
            "CREATE TABLE IF NOT EXISTS alerts(account, reset, threshold, "
            "PRIMARY KEY(account, reset, threshold))"
        )
        for threshold in (30, 15, 5):
            if remaining <= threshold:
                row = conn.execute(
                    "INSERT OR IGNORE INTO alerts VALUES(?,?,?)",
                    (account, reset, threshold),
                )
                if row.rowcount:
                    events.append(threshold)
    conn.close()
    return events


def git(*args: str) -> str:
    """在本仓库执行只读的 Git 子命令 args，返回 UTF-8 文本。"""
    return subprocess.check_output(
        ["git", *args], cwd=ROOT, text=True, encoding="utf-8"
    ).strip()


def check_frozen(root: Path) -> None:
    """核对 root 仓库的实验代码和权重，统一换行后检查每份 SHA-256。"""
    ledger = root / "docs/decisions/weights-v2.2.json"
    files = json.loads(ledger.read_text(encoding="utf8"))["sha256_utf8_lf"]
    expected = {
        f"robot_control_lab/weights/{task}-{method}-{seed}.json"
        for task in ("motor", "rover", "rotor", "cartpole")
        for method in ("ppo", "sac")
        for seed in (11, 22, 33)
    }
    expected.update(
        {
            "robot_control_lab/cases.py",
            "robot_control_lab/study.py",
            "robot_control_lab/metrics.py",
            "docs/decisions/lab-v2.2.json",
        }
    )
    if not expected.issubset(files):
        raise ValueError("正式评测文件登记不完整")
    supplement = root / "docs/decisions/weights-v2.3.json"
    updates = json.loads(supplement.read_text(encoding="utf8"))["sha256_utf8_lf"]
    balance = {
        f"robot_control_lab/balance_weights/cartpole-{method}-{seed}.json"
        for method in ("ppo", "sac")
        for seed in (11, 22, 33)
    }
    balance.update(
        {
            "robot_control_lab/balance.py",
            "robot_control_lab/balance_training.py",
            "docs/decisions/002-balance.md",
        }
    )
    if balance != set(updates) or balance.intersection(files):
        raise ValueError("倒立摆登记不完整或与旧版重叠")
    for name, expected_hash in {**files, **updates}.items():
        path = (root / name).resolve()
        if not path.is_relative_to(root.resolve()):
            raise ValueError("只核对本仓库文件")
        payload = path.read_text(encoding="utf8").encode("utf8")
        if sha256(payload).hexdigest() != expected_hash:
            raise ValueError(f"冻结文件有变化，需复核并更新实验登记：{name}")


def main() -> None:
    """检查登记信息或显示实际分支与接手步骤，异常时以非零状态退出。"""
    cli = argparse.ArgumentParser()
    cli.add_argument("mode", choices=["check", "resume", "quota"])
    cli.add_argument("--account", help="本机账号别名和模型组")
    cli.add_argument("--reset", type=int, help="窗口重置的 Unix 时间")
    cli.add_argument("--remaining", type=float, help="剩余百分比")
    args = cli.parse_args()
    if args.mode == "quota":
        if not args.account or not args.reset or args.remaining is None:
            cli.error("需要提供账号别名、重置时间和剩余额度")
        db = ROOT / "runs" / "quota.sqlite"
        db.parent.mkdir(exist_ok=True)
        print(quota_events(db, args.account, args.reset, args.remaining))
        return
    files = sorted((ROOT / "docs/tasks").glob("*.json"))
    if not files:
        raise SystemExit("没有可接手的任务")
    if args.mode == "resume":
        print(git("status", "--short", "--branch"))
        print(git("log", "-1", "--oneline"))
    for path in files:
        task = json.loads(path.read_text(encoding="utf-8"))
        check_task(task)
        if args.mode == "resume":
            for key in ("base", "verified"):
                git("rev-parse", "--verify", task[key] + "^{commit}")
            print(json.dumps(task, ensure_ascii=False, indent=2))
    if args.mode == "check":
        check_frozen(ROOT)
        issues = []
        for name in git("ls-files", "*.py").splitlines():
            issues.extend(check_docs(ROOT / name))
        if issues:
            raise SystemExit("\n".join(issues))
        print("中文说明与交接记录检查通过")


if __name__ == "__main__":
    main()
