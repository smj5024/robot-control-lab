"""只按开发组选择推力修正方案。保持原评分，独立评测不参加优化。"""

from robot_control_lab.speed_guard import GuardConfig


def design() -> dict[str, GuardConfig]:
    """无入参。返回三轮各三种开发配置，按登记顺序排列。"""
    # 第一轮分开看仅削弱新息、仅预测速度与两者组合。
    result = {
        "g11": GuardConfig(0.15, 0.044, 0.0),
        "g12": GuardConfig(0.0, 0.044, 0.32),
        "g13": GuardConfig(0.12, 0.044, 0.32),
    }
    # 第二轮调整削弱比例和软限幅余量，第三轮增加四拍预测检查。
    for i, preview in ((2, False), (3, True)):
        result[f"g{i}1"] = GuardConfig(0.05, 0.045, 0.20, preview)
        result[f"g{i}2"] = GuardConfig(0.08, 0.045, 0.40, preview)
        result[f"g{i}3"] = GuardConfig(0.08, 0.046, 0.50, preview)
    return result


def scores(report: dict) -> dict:
    """按方法提取开发报告 report 的逐回合均值和计数，返回可复核的选优表。"""
    result = {}
    for name, row in report["all"]["closed"].items():
        result[name] = {
            **row["jitter"],
            "clean": report["clean"]["closed"][name]["success"],
            "failure": row["failure"],
            "success": row["success"],
            "over": row["tail"]["above"][1],
            "recovered": report["pulse"]["closed"][name]["metric_counts"]["recovery_s"],
            "points": row["points"]["total"],
        }
    return result


def issues(row: dict, base: dict) -> list[str]:
    """对照原 a12 的指标 base，返回开发行 row 未通过的限制。"""
    reasons = []
    for key in ("theta_rad", "omega_rad_s"):
        if row[key] > base[key] * 1.0025:
            reasons.append(key)
    if row["failure"] or row["clean"] < base["clean"]:
        reasons.append("异常或无噪声退化")
    if row["recovered"] < base["recovered"]:
        reasons.append("恢复数下降")
    if row["speed_m_s"] > 1.05 * base["speed_m_s"]:
        reasons.append("车速均方根增加超过 5%")
    if row["du_N"] > base["du_N"] * 0.99:
        reasons.append("推力差均方根降幅不足 1%")
    if row["over"] >= base["over"]:
        reasons.append("超速次数未减少")
    return reasons


def select(data: dict, names: list[str]) -> str:
    """给定开发指标 data 和候选顺序 names，返回入选编号。无合格项时阻止评测。"""
    if names != list(design()) or set(data) != {*names, "current", "kf", "adaptive"}:
        raise ValueError("候选顺序或基准有误")
    base = data["adaptive"]
    eligible = [name for name in names if not issues(data[name], base)]
    if not eligible:
        raise ValueError("没有满足保护条件的方案，保留 a12")

    def rank(name: str) -> tuple:
        """给定编号 name，返回成功、恢复、超速、综合分及推力抖动排序元组。"""
        row = data[name]
        return (
            row["success"],
            row["recovered"],
            -row["over"],
            row["points"],
            -row["du_N"],
        )

    best = max(eligible, key=rank)
    if data[best]["success"] <= base["success"]:
        raise ValueError("开发组成功数未提高，保留 a12")
    return best
