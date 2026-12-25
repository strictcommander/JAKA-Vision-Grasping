"""只读复核当前正式标定的五个点，验收条件由联合标定程序决定。"""

import numpy as np

from geometry import POINT_NAMES, _center_fit, _pose_data


def _held_out(table, positions, index):
    # 重新排列全部数据。每次只用前四行同时求转角、平移和三指中心偏移。
    order = [i for i in range(5) if i != index] + [index]
    xy = table[order]
    try:
        rotation, corrected, _ = _center_fit(xy, positions[order])
        delta = xy[4] - xy[:4].mean(axis=0)
        predicted = corrected[:4, :2].mean(axis=0) + rotation @ delta
        error = float(np.linalg.norm(predicted - corrected[4, :2]))
        if not np.isfinite(error):
            raise ValueError("误差计算出现无效数值。")
        return error
    except (ValueError, np.linalg.LinAlgError) as exc:
        # 原算法的报错中“右下点”特指传入的末行，这里它可能为任何一点。
        detail = str(exc).replace("右下点", "被留出的点").replace("前四点", "其余四点")
        raise ValueError(f"留出{POINT_NAMES[index]}点时无法复核。{detail}") from exc


def assess(session):
    """按中心、左上、右上、左下、右下的顺序复核，右下点同时用于正式验证。"""
    if not session.result or session.result.get("model") != "three_finger_center":
        raise ValueError("请先完成三指中心联合标定。")
    table = np.asarray(session.table(), dtype=float)
    if table.shape != (5, 2) or not np.isfinite(table).all() or len(session.poses) != 5:
        raise ValueError("请核对当前标定的五个点位。")
    positions, _, _ = _pose_data(session.poses)
    errors = [_held_out(table, positions, i) for i in range(5)]
    check = session.result["check_mm"]
    if not np.isclose(errors[4], check, rtol=0, atol=1e-9):
        raise ValueError("右下点验证误差与当前标定结果不一致。")
    return dict(held_out_mm=errors, check_mm=check)
