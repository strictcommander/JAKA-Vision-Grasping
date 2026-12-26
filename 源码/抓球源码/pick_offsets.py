"""抓取补偿独立于相机、联合标定和三球实测记录。"""

from collections.abc import Mapping
from dataclasses import asdict, dataclass
import json
from math import isfinite
from pathlib import Path
from tempfile import NamedTemporaryFile
from types import MappingProxyType

from ball_vision import CAMERA_HEIGHT_MM, check_camera_height
from grip_motion import CLOSE_MAX_LEAD, check_close_max_lead
from heights import BALLS


FILENAME = "抓球偏移.json"
MAX_RIGHT = 30
MAX_DOWN = 10
DEFAULT_FINGER_YAW_DEG = None  # 需按实际安装填写。
DEFAULT_TIP_FLOOR_MM = None  # 需按实际安装填写。


def _mm(value):
    if (type(value) not in (int, float) or (type(value) is float and not isfinite(value))
            or round(value, 1) != value):
        raise ValueError("请输入毫米数，最多一位小数。")
    return value


def _optional_number(value, label):
    if value is None:
        return None
    if type(value) not in (int, float):
        raise ValueError(f"{label}请填数字或留空。")
    try:
        number = float(value)
    except OverflowError as exc:
        raise ValueError(f"{label}数值过大。") from exc
    if not isfinite(number):
        raise ValueError(f"{label}须为有限数。")
    return number


@dataclass(frozen=True)
class Offset:
    right_mm: tuple
    down_mm: float
    close_max_lead: float = CLOSE_MAX_LEAD

    def __post_init__(self):
        if not isinstance(self.right_mm, (list, tuple)) or len(self.right_mm) != 9:
            raise ValueError("请按 1 到 9 格的顺序填写九个水平偏移。")
        values = tuple(self.right_mm)
        for cell, value in enumerate(values, 1):
            if abs(_mm(value)) > MAX_RIGHT:
                raise ValueError(f"第 {cell} 格水平偏移须在 ±{MAX_RIGHT} mm 内。")
        if abs(_mm(self.down_mm)) > MAX_DOWN:
            raise ValueError(f"高度偏移须在 ±{MAX_DOWN} mm 内。")
        object.__setattr__(self, "right_mm", values)
        object.__setattr__(self, "close_max_lead", check_close_max_lead(self.close_max_lead))

    def right(self, cell):
        # 始终按识别的原格号计算，补偿后的抓取点不再参与分格。
        if type(cell) is not int or not 1 <= cell <= 9:
            raise ValueError("需要有效的九宫格格号。")
        return self.right_mm[cell-1]


@dataclass(frozen=True, eq=False)
class Corrections(Mapping):
    """按球名读取偏移和手指跟随偏差，摄像头与手部安装参数由三种球共用。"""
    by_ball: Mapping
    camera_height_mm: float = CAMERA_HEIGHT_MM
    finger_yaw_deg: float | None = None  # 从三指中心指向单指，工具 +X 转向 +Y 为正。
    tip_floor_mm: float | None = None  # 竖直张开时，抓取 Z 减去最低指尖离桌高度。

    def __post_init__(self):
        if (not isinstance(self.by_ball, Mapping) or self.by_ball.keys() != BALLS.keys()
                or any(type(item) is not Offset for item in self.by_ball.values())):
            raise ValueError("请提供三种球的完整偏移设置。")
        object.__setattr__(self, "by_ball", MappingProxyType(dict(self.by_ball)))
        object.__setattr__(self, "camera_height_mm", check_camera_height(self.camera_height_mm))
        angle = _optional_number(self.finger_yaw_deg, "单指安装角")
        if angle is not None and not -180 <= angle <= 180:
            raise ValueError("单指安装角须在 −180° 至 180° 之间。")
        object.__setattr__(self, "finger_yaw_deg", angle)
        object.__setattr__(self, "tip_floor_mm", _optional_number(self.tip_floor_mm, "指尖基准 Z"))

    def __getitem__(self, name):
        return self.by_ball[name]

    def __iter__(self):
        return iter(self.by_ball)

    def __len__(self):
        return len(self.by_ball)

    def __eq__(self, other):
        if isinstance(other, Corrections):
            return (self.camera_height_mm == other.camera_height_mm
                    and self.finger_yaw_deg == other.finger_yaw_deg
                    and self.tip_floor_mm == other.tip_floor_mm and self.by_ball == other.by_ball)
        return (self.camera_height_mm == CAMERA_HEIGHT_MM and self.finger_yaw_deg is None
                and self.tip_floor_mm is None and self.by_ball == other)


DEFAULTS = Corrections({
    "baseball": Offset((10., 10., 20.) * 3, 5.),
    "tennis": Offset((5.,) * 9, 5.),
    "pingpong": Offset((5.,) * 9, 0.),
}, finger_yaw_deg=DEFAULT_FINGER_YAW_DEG, tip_floor_mm=DEFAULT_TIP_FLOOR_MM)


def _decode(row):
    # 旧设置仅在内存展开。旧右列增量可大于 30 mm，限制的是相加后的实际偏移。
    if isinstance(row, dict) and row.keys() == {"right_mm", "extra_mm", "down_mm"}:
        base, extra = _mm(row["right_mm"]), _mm(row["extra_mm"])
        return Offset((base, base, round(base + extra, 1)) * 3, row["down_mm"])
    return Offset(**row)


def load_offsets(root):
    path = Path(root) / FILENAME
    try:
        raw = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return DEFAULTS
    try:
        data = json.loads(raw)
        if not isinstance(data, dict):
            raise ValueError("设置格式有误。")
        # 旧文件缺少的字段只在内存补入默认值。明确清空的安装参数保留为未知。
        height = data.pop("camera_height_mm", CAMERA_HEIGHT_MM)
        yaw = data.pop("finger_yaw_deg", DEFAULT_FINGER_YAW_DEG)
        floor = data.pop("tip_floor_mm", DEFAULT_TIP_FLOOR_MM)
        if set(data) != set(BALLS):
            raise ValueError("缺少三球偏移或存在未知球种。")
        return Corrections({name: _decode(data[name]) for name in BALLS}, height, yaw, floor)
    except (ValueError, TypeError, OverflowError) as exc:
        raise ValueError(f"{FILENAME} 格式或数值有误，请核对后重新读取。") from exc


def save_offsets(root, offsets):
    path = Path(root) / FILENAME
    if not isinstance(offsets, Corrections):
        offsets = Corrections(offsets)
    data = {name: asdict(offsets[name]) for name in BALLS}
    data["camera_height_mm"] = offsets.camera_height_mm
    data["finger_yaw_deg"] = offsets.finger_yaw_deg
    data["tip_floor_mm"] = offsets.tip_floor_mm
    # 同目录写完再替换，保存失败时原设置仍可读取。
    temp = NamedTemporaryFile(dir=path.parent, prefix=".抓球偏移-", delete=False,
                              mode="w", encoding="utf-8")
    pending = Path(temp.name)
    try:
        with temp:
            json.dump(data, temp, ensure_ascii=False, indent=2, allow_nan=False)
        pending.replace(path)
    finally:
        pending.unlink(missing_ok=True)
