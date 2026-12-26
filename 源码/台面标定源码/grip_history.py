"""按球种保存手动停止后的三指反馈、控制设置及本次高度。"""

from datetime import datetime
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from heights import BALLS, _latest, load_heights
from hand import DRIVE_MAX, valid_current_limits

HEIGHT_KEYS = ("recorded_at", "z_mm", "calibration", "current_tool_id", "current_user_id")
ANGLES = ("start_deg", "target_deg", "angles_deg")
VECTORS = (*ANGLES, "currents_ma", "peak_ma", "limit_ma", "normal_raw_n", "drive_by_finger")
FIELDS = {"schema_version", "ball", "height", "recorded_at", "control_mode", "drive_setting",
          "force_verified", "firmware", *VECTORS}


def _finite(value):
    return type(value) is int or (type(value) is float and math.isfinite(value))


def _validate(data, ball):
    if (not isinstance(data, dict) or data.keys() != FIELDS or data["schema_version"] != 1
            or data["ball"] != ball or data["firmware"] != "0x6a07" or data["control_mode"] != "0x66"):
        raise ValueError("力度记录的格式、球种、固件或控制模式不符。")
    # 力矩控制参数是设备指令值。触觉硬件尚未核实，仅保留压力接口原始读数。
    if data["force_verified"] is not False:
        raise ValueError("本次试验未验证指尖测力。")
    if type(data["drive_setting"]) is not int or not 200 <= data["drive_setting"] <= DRIVE_MAX[ball]:
        raise ValueError("力矩设定超出当前球种的范围。")
    height = data.get("height")
    if (not isinstance(height, dict) or not _finite(height.get("z_mm"))
            or not isinstance(height.get("calibration"), str) or not height["calibration"]
            or any(type(height.get(k)) is not int or height[k] < 0 for k in HEIGHT_KEYS[-2:])):
        raise ValueError("缺少有效的高度来源。")
    for stamp in (height.get("recorded_at"), data.get("recorded_at")):
        if not isinstance(stamp, str) or datetime.fromisoformat(stamp).tzinfo is None:
            raise ValueError("记录时间无效或缺少时区。")
    for key in VECTORS:
        vector = data[key]
        if not isinstance(vector, list) or len(vector) != 3 or not all(map(_finite, vector)):
            raise ValueError("三指反馈不完整或数值异常。")
        if key in ANGLES and not all(0 <= angle <= 75 for angle in vector):
            raise ValueError("三指角度超出 0 至 75 度范围。")
    if (max(data["drive_by_finger"]) != data["drive_setting"]
            or any(type(v) is not int or v < 200 for v in data["drive_by_finger"])):
        raise ValueError("三指的力矩设定记录无效。")
    if not valid_current_limits(data["limit_ma"]):
        raise ValueError("三指电流保护值不一致或不在允许范围内。")
    for current, peak, limit in zip(data["currents_ma"], data["peak_ma"], data["limit_ma"]):
        if not abs(current) <= peak <= limit:
            raise ValueError("三指电流、峰值或硬件限流值异常。")


def load_grips(results):
    """只读每种球的最新记录，损坏时直接报错。"""
    folder = Path(results) / "抓取力度"
    grips = {}
    for ball in BALLS:
        path = _latest(folder, ball)
        if path is not None:
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
                _validate(data, ball)
            except ValueError as exc:
                raise ValueError(f"无法读取 {path.name}，{exc}") from exc
            grips[ball] = data
    return grips


def save_grip(results, ball, height, sample):
    """仅在操作者主动停止且已取得停止后反馈时调用。"""
    if ball not in BALLS or not isinstance(height, dict) or not isinstance(sample, dict):
        raise ValueError("缺少球种、高度或停止后的读数。")
    data = {**sample, "schema_version": 1, "ball": ball,
            "height": {key: height.get(key) for key in HEIGHT_KEYS}}
    _validate(data, ball)
    folder = Path(results) / "抓取力度"
    folder.mkdir(exist_ok=True)
    last = _latest(folder, ball)
    version = int(last.stem.split("_")[-1]) + 1 if last else 1
    if version > 99999999:
        raise ValueError("力度记录序号超出范围。")
    target = folder / f"{BALLS[ball]}_{version:08d}.json"
    temp = NamedTemporaryFile(dir=folder, suffix=".tmp", mode="w", delete=False,
                              encoding="utf-8", newline="\n")
    pending = Path(temp.name)
    try:
        with temp as file:
            json.dump(data, file, ensure_ascii=False, indent=2, allow_nan=False)
            file.flush()
            os.fsync(file.fileno())
        # 发布前复查，避免把旧试验的测量结果关联到新高度。
        if load_heights(results).get(ball) != height:
            raise ValueError("试验期间高度记录已变化，本次力度未保存。")
        pending.rename(target)
    except Exception:
        pending.unlink(missing_ok=True)
        raise
    return data
