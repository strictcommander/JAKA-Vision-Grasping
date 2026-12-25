"""九宫格桌面坐标到机器人 XY 的保距标定。坐标用毫米，姿态用度。"""

from itertools import combinations

import numpy as np


POINT_NAMES = ("中心", "左上", "右上", "左下", "右下")
ERROR_MM = 5.0
# 平面点位的可分辨性和三指中心高度差独立于联合标定的验收误差。
GRID_TOLERANCE_MM = 3.0
Z_SPAN_MM = 3.0


class ErrorLimitExceeded(ValueError):
    """只在求解有效且平面误差超限时允许用户确认本次结果。"""

    def __init__(self, peak_index, peak, check):
        self.errors = (peak, check)
        super().__init__(f"{POINT_NAMES[peak_index]}拟合偏差 {peak:.3f} mm，"
                         f"右下验证偏差 {check:.3f} mm。误差限为 {ERROR_MM:g} mm。")


def over_error_limit(result):
    errors = _numbers([result["max_mm"], result["check_mm"]], (2,), "联合标定误差")
    if np.any(errors < 0):
        raise ValueError("联合标定误差不能为负数。")
    return bool(errors.max() > ERROR_MM + 1e-9)


def _numbers(values, shape, name):
    try:
        raw = np.asarray(values, dtype=object)
        if raw.shape != shape or any(isinstance(v, (bool, np.bool_)) or
                                     not isinstance(v, (int, float, np.integer, np.floating))
                                     for v in raw.flat):
            raise ValueError
        result = raw.astype(float)
        if not np.isfinite(result).all():
            raise ValueError
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{name}缺少有效数值。") from exc
    return result


def table_points(corners):
    """输入左上、右上、左下、右下四个内交点，在台面上求两条对角线的交点。"""
    grid = _numbers(corners, (4, 2), "四个桌面内交点")
    tl, tr, bl, br = grid
    # 桌面 X 向右、Y 向上，允许纸张相对坐标轴倾斜，横边应比竖边更接近水平。
    if (any(dx <= abs(dy) for dx, dy in (tr - tl, br - bl)) or
            any(-dy <= abs(dx) for dx, dy in (bl - tl, br - tr))):
        raise ValueError("请按左上、右上、左下、右下的顺序标出四个内交点。")
    diagonals = np.column_stack((br - tl, tr - bl))
    if np.linalg.matrix_rank(diagonals) != 2:
        raise ValueError("内交点接近共线，无法确定九宫格中心。")
    # 两条对角线均在内部相交，才构成凸四边形。
    u, v = np.linalg.solve(diagonals, tr - tl)
    if not (0 < u < 1 and 0 < v < 1):
        raise ValueError("四个内交点未构成凸四边形。")
    center = tl + u * (br - tl)
    points = np.vstack((center, grid))
    if any(np.linalg.norm(a - b) <= 2 * GRID_TOLERANCE_MM for a, b in combinations(points, 2)):
        raise ValueError("内交点与其他点太近，无法在标定误差范围内区分。")
    return points.tolist()


def _rotation(angles):
    rx, ry, rz = np.deg2rad(_numbers(angles, (3,), "机械臂姿态"))
    sx, sy, sz = np.sin([rx, ry, rz])
    cx, cy, cz = np.cos([rx, ry, rz])
    # 按固定轴 RPY，列向量的旋转矩阵为 Rz · Ry · Rx。
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @
            np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @
            np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))


def orientation_difference_deg(a, b):
    """比较两个 [rx, ry, rz] 姿态之间的实际转角，跨越 ±180° 也适用。"""
    r = _rotation(a).T @ _rotation(b)
    # 反对称部分给出 2 sin θ，迹减一给出 2 cos θ。
    sine = np.linalg.norm([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return float(np.rad2deg(np.arctan2(sine, np.trace(r) - 1)))


def _pose_data(poses):
    if not isinstance(poses, (list, tuple)) or not 1 <= len(poses) <= 5:
        raise ValueError("需要一到五个已记录的机械臂位置。")
    positions = []
    for pose in poses:
        if not isinstance(pose, dict):
            raise ValueError("机械臂位置记录不完整。")
        xyzrpy = _numbers(pose.get("actual_position"), (6,), "机械臂位置")
        if _numbers(pose.get("z_mm"), (), "末端高度") != xyzrpy[2]:
            raise ValueError("记录的高度与末端位置不符。")
        if not isinstance(pose.get("recorded_at"), str) or not pose["recorded_at"].strip():
            raise ValueError("缺少机械臂位置的记录时间。")
        for key, name in (("current_tool_id", "工具"), ("current_user_id", "用户坐标系")):
            if type(pose.get(key)) is not int or pose[key] < 0:
                raise ValueError(f"缺少有效的{name}编号。")
            if pose[key] != poses[0][key]:
                raise ValueError(f"各点使用的{name}不一致，请切换回原设置。")
        positions.append(xyzrpy)
    positions = np.asarray(positions)
    dz = float(np.ptp(positions[:, 2]))
    angle = max((orientation_difference_deg(a, b)
                 for a, b in combinations(positions[:, 3:], 2)), default=0.0)
    # 手腕倾斜会改变工具点的高度。仅当工具轴在竖直方向的投影相同时，
    # 两点的原始高度差才等于三指中心高度差，可以在记录时直接判断。
    for a, b in combinations(positions, 2):
        if (abs(a[2] - b[2]) > Z_SPAN_MM + 1e-9
                and np.linalg.norm(_rotation(a[3:])[2] - _rotation(b[3:])[2]) < 1e-12):
            raise ValueError(f"三指中心高度差 {abs(a[2]-b[2]):.2f} mm，要求不超过 {Z_SPAN_MM:g} mm。")
    return positions, dz, angle


def validate_poses(poses):
    """每次新增或重录点位后校验所有已记录点，不接受空占位。"""
    _pose_data(poses)


def _unit_minima(a, y):
    """在 c²+s²=1 上求 ||a·[c,s]-y|| 的全局最小值，保留并列解。"""
    values, axes = np.linalg.eigh(a.T @ a)
    gap = values[1] - values[0]
    b = axes.T @ (a.T @ y)
    length = np.linalg.norm(b)
    tol = 64 * np.finfo(float).eps * max(1., values[1], length)
    if gap <= tol:
        if length <= tol:
            return []
        return [axes @ (b / length)]
    if abs(b[0]) <= tol and abs(b[1]) <= gap:
        s = b[1] / gap
        c = np.sqrt(1 - s*s)
        return [axes @ [sign*c, s] for sign in (1, -1)]
    # 在特征基下，乘子移到正半轴后，解的模长随乘子单调减小。
    low, high = 0., length
    while high - low > np.finfo(float).eps * high:
        mid = (low + high) / 2
        if mid == low or mid == high:
            break
        if np.hypot(b[0]/mid, b[1]/(mid+gap)) > 1:
            low = mid
        else:
            high = mid
    return [axes @ (b / [high, high+gap])]


def _center_fit(table, positions):
    """仅用前四点同时求平面刚性映射和固定手型下的三指中心偏移。"""
    # 物理关系为 p_i + R_i d = [Q u_i + t, h]。减去四点均值消去平移及高度。
    rotations = np.array([_rotation(p[3:]) for p in positions])
    delta = rotations - rotations[0]
    dmat = (delta[:4] - delta[:4].mean(axis=0)).reshape(-1, 3)
    left, singular, vt = np.linalg.svd(dmat, full_matrices=False)
    rank = int(np.sum(singular > 64 * np.finfo(float).eps * max(1., singular[0])))
    # 比如仅绕竖直轴转动时，轴向偏移无法测出，但不会影响同类姿态的平面定位。
    # 验证点如需未测出的分量，禁止利用该点反推偏移或假定偏移为零。
    if np.linalg.norm(delta[4] @ vt[rank:].T) > 1e-12:
        raise ValueError("前四点的朝向变化不足以校正右下点。请从不同方向倾斜手腕，重录前四点中的两点。")
    u = left[:, :rank]
    raw = positions[:4, :3]
    y = (raw - raw.mean(axis=0)).ravel()
    xy = table[:4] - table[:4].mean(axis=0)
    candidates = []
    for side in (1, -1):
        x, v = xy.T
        a = np.zeros((4, 3, 2))
        a[:, 0, 0], a[:, 0, 1] = x, -side*v
        a[:, 1, 0], a[:, 1, 1] = side*v, x
        a = a.reshape(-1, 2)
        # 给定平面转角时，偏移对残差的贡献是线性的，可正交投影消去。
        for q in _unit_minima(a - u @ (u.T @ a), y - u @ (u.T @ y)):
            c, s = q
            rotation = np.array([[c, -side*s], [s, side*c]])
            rhs = a @ q - y
            offset = vt[:rank].T @ ((u.T @ rhs) / singular[:rank])
            error = float(np.linalg.norm(dmat @ offset - rhs))
            candidates.append((error, rotation, offset))
    candidates.sort(key=lambda item: item[0])
    if not candidates:
        raise ValueError("前四点无法确定桌面方向，请重新对点。")
    error, rotation, offset = candidates[0]
    for other, rot, off in candidates[1:]:
        if abs(other-error) < 1e-9 and (np.linalg.norm(rot-rotation) > 1e-9
                                      or np.linalg.norm(dmat @ (off-offset)) > 1e-9):
            raise ValueError("前四点不能唯一确定三指中心，请换不同的手腕朝向重新对点。")
    # 统一换算到记录中心点时的手腕朝向。最终矩阵仍输出控制器工具点 XY。
    correction = delta @ offset
    corrected = positions[:, :3] + correction
    details = dict(model="three_finger_center", offset_rank=rank,
                   tcp_to_center_tool_mm=offset.tolist() if rank == 3 else None,
                   corrections_mm=correction.tolist(), reference_positions_mm=corrected.tolist())
    return rotation, corrected, details


def solve(points, poses, *, legacy=False, confirmed_errors=None):
    """前四点拟合，右下点独立验算。矩阵左乘列向量 [桌面 X, 桌面 Y, 1]。"""
    table = _numbers(points, (5, 2), "五个桌面点")
    expected = table_points(table[1:])
    if not np.allclose(table[0], expected[0], rtol=0, atol=1e-6):
        raise ValueError("中心与内交点不匹配，请重新选择桌面点。")
    positions, dz, angle = _pose_data(poses)
    if len(poses) != 5:
        raise ValueError("请先记录全部五个机械臂位置。")
    details = {}
    if legacy:
        # 只用于复核原有正式结果，不把旧数据当作三指中心标定。
        if dz > Z_SPAN_MM or angle > 3.0 + 1e-9:
            raise ValueError("旧版记录的姿态或高度不符合原标定条件。")
        robot = positions[:, :2]
    else:
        rotation, corrected, details = _center_fit(table, positions)
        details["raw_z_span_mm"] = dz
        dz = float(np.ptp(corrected[:, 2]))
        if dz > Z_SPAN_MM + 1e-9:
            raise ValueError(f"校正后三指中心高度差 {dz:.2f} mm，超过 {Z_SPAN_MM:g} mm。请核对手指开合和对点高度。")
        robot = corrected[:, :2]
    origin, target = table[:4].mean(axis=0), robot[:4].mean(axis=0)
    x, y = table[:4] - origin, robot[:4] - target
    # 若前四点有可能在允许误差内落到同一条直线上，无法可靠确定手性。
    for centered in (x, y):
        if np.linalg.svd(centered, compute_uv=False)[-1] / np.sqrt(len(centered)) <= GRID_TOLERANCE_MM:
            raise ValueError("拟合点过于集中或接近共线，请检查点位。")
    cross = x.T @ y
    if np.linalg.matrix_rank(cross) != 2:
        raise ValueError("点位对应关系退化，请检查各点是否录错。")
    if legacy:
        u, _, vt = np.linalg.svd(cross)
        rotation = vt.T @ u.T
    transform = np.eye(3)
    transform[:2, :2] = rotation
    transform[:2, 2] = target - rotation @ origin
    predicted = table @ rotation.T + transform[:2, 2]
    errors = np.linalg.norm(predicted - robot, axis=1)
    if not np.isfinite(errors).all():
        raise ValueError("标定计算出现无效数值。")
    peak_index = int(np.argmax(errors[:4]))
    peak, check = float(errors[peak_index]), float(errors[4])
    exceeded = over_error_limit(dict(max_mm=peak, check_mm=check))
    if confirmed_errors is not None:
        approved = _numbers(confirmed_errors, (2,), "已确认的标定误差")
        if legacy or not exceeded or not np.allclose(approved, (peak, check), atol=1e-9, rtol=0):
            raise ValueError("本次误差与已确认的结果不一致，请重新核对。")
        details["error_confirmed"] = True
    elif exceeded:
        raise ErrorLimitExceeded(peak_index, peak, check)
    determinant = float(np.linalg.det(rotation))
    return dict(matrix_mm=transform.tolist(), errors_mm=errors.tolist(),
                rms_mm=float(np.sqrt(np.mean(errors[:4] ** 2))), max_mm=peak, check_mm=check,
                determinant=determinant, handedness="same" if determinant > 0 else "opposite",
                current_tool_id=poses[0]["current_tool_id"], current_user_id=poses[0]["current_user_id"],
                z_span_mm=dz, orientation_span_deg=angle, reference_pose=positions[0].tolist(),
                **details)
