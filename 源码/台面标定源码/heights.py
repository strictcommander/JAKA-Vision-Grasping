"""只接收 JAKA 状态，按球种保存机械臂实际末端高度。"""

import codecs
from datetime import datetime
from ipaddress import IPv4Address
import json
import math
import os
from pathlib import Path
import socket
from tempfile import NamedTemporaryFile
from time import monotonic


BALLS = {"baseball": "棒球", "tennis": "网球", "pingpong": "乒乓球"}
CONTROLLER = (os.environ.get("JAKA_IP", "").strip(), 10000)
TIMEOUT = 5.0
MAX_PACKET = 65536


def require_controller_ip():
    """离线模拟无需配置，连接前检查启动时读入的控制器地址。"""
    ip = CONTROLLER[0]
    if not ip:
        raise ValueError("请先设置环境变量 JAKA_IP 为机械臂控制器的 IPv4 地址，再启动程序。")
    try:
        return str(IPv4Address(ip))
    except ValueError as exc:
        raise ValueError("环境变量 JAKA_IP 不是有效的 IPv4 地址。") from exc


def _receive():
    # 点击后新建只读连接。10000 端口主动推送，不发送命令，也不复用上次的数据。
    ip = require_controller_ip()
    deadline = monotonic() + TIMEOUT
    decoder = codecs.getincrementaldecoder("utf-8")()
    stream = ""
    size = 0
    with socket.create_connection((ip, CONTROLLER[1]), timeout=TIMEOUT) as conn:
        while size < MAX_PACKET:
            remaining = deadline - monotonic()
            if remaining <= 0:
                raise TimeoutError
            conn.settimeout(remaining)
            chunk = conn.recv(MAX_PACKET - size)
            if not chunk:
                raise ConnectionError("机械臂断开连接，未收到完整状态。")
            size += len(chunk)
            stream += decoder.decode(chunk)
            try:
                # 一帧可能分多次到达，一次接收也可能包含下一帧。
                data, end = json.JSONDecoder().raw_decode(stream)
            except json.JSONDecodeError:
                continue
            if not isinstance(data, dict) or data.get("len") != len(stream[:end].encode("utf-8")):
                raise ValueError("机械臂返回的状态长度不符。")
            return data
    raise ValueError("机械臂状态包过长或格式错误。")


def _actual_z(data):
    values = data.get("actual_position")
    if (not isinstance(values, list) or len(values) != 6
            or not all(type(v) in (int, float) and math.isfinite(v) for v in values)):
        raise ValueError("机械臂实际末端位置无效。")
    for key in ("current_tool_id", "current_user_id"):
        if type(data.get(key)) is not int or data[key] < 0:
            raise ValueError("缺少有效的工具或用户坐标系编号。")
    return values[2]


def read_pose():
    """使用实际工具中心点反馈，平移单位为毫米，旋转单位为度。"""
    try:
        status = _receive()
    except TimeoutError as exc:
        raise TimeoutError(f"读取超时，请检查机械臂 {CONTROLLER[0]} 的连接。") from exc
    try:
        if (status["errcode"] != "0x0" or status["emergency_stop"] != 0
                or status["protective_stop"] != 0 or status["on_soft_limit"] != 0):
            raise ValueError("机械臂报警或处于停止保护状态，请检查控制器。")
        if status["powered_on"] != 1:
            raise ValueError("机械臂未上电。")
        if (status["inpos"] is not True or status["drag_status"] is not False
                or status["curr_tcp_trans_vel"] != 0):
            raise ValueError("请结束拖动，等机械臂停稳后再记录。")
        pose = {key: status[key] for key in ("actual_position", "current_tool_id", "current_user_id")}
    except KeyError as exc:
        raise ValueError(f"机械臂状态缺少字段 {exc.args[0]}。") from exc
    # position 是指令位置，actual_position 才是控制器实际反馈。
    pose["z_mm"] = _actual_z(pose)
    pose["recorded_at"] = datetime.now().astimezone().isoformat(timespec="microseconds")
    return pose


def _latest(folder, ball):
    return max(folder.glob(BALLS[ball] + "_" + "[0-9]" * 8 + ".json"), default=None)


def _validate_record(data):
    if type(data.get("z_mm")) not in (int, float) or data["z_mm"] != _actual_z(data):
        raise ValueError("保存的高度与实际末端位置不一致。")
    if not isinstance(data.get("recorded_at"), str):
        raise ValueError("缺少记录时间。")
    datetime.fromisoformat(data["recorded_at"])


def load_heights(results):
    """每种球取最新一次记录。最新记录损坏时明确报错。"""
    folder = Path(results) / "抓取高度"
    heights = {}
    for ball in BALLS:
        path = _latest(folder, ball)
        if path is None:
            continue
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            if (not isinstance(data, dict) or data.get("schema_version") != 1
                    or data.get("ball") != ball or not data.get("calibration")):
                raise ValueError("记录格式或球类不符。")
            _validate_record(data)
        except ValueError as exc:
            raise ValueError(f"无法读取 {path.name}，{exc}") from exc
        heights[ball] = data
    return heights


def save_height(results, calibration, ball, pose):
    """每次新建一份完整记录，旧值和标定文件保持原样。"""
    _validate_record(pose)
    folder = Path(results) / "抓取高度"
    folder.mkdir(exist_ok=True)
    data = {
        "schema_version": 1, "ball": ball, "calibration": Path(calibration).name,
        "controller_ip": CONTROLLER[0], "pose_units": ["mm", "mm", "mm", "deg", "deg", "deg"],
        **pose,
    }
    last = _latest(folder, ball)
    version = int(last.stem.split("_")[-1]) + 1 if last else 1
    target = folder / f"{BALLS[ball]}_{version:08d}.json"
    # 只在完整写入后发布。Windows 的 rename 遇到同名文件会失败，不会覆盖它。
    temp = NamedTemporaryFile(dir=folder, suffix=".tmp", delete=False, mode="w",
                              encoding="utf-8", newline="\n")
    pending = Path(temp.name)
    try:
        with temp as file:
            json.dump(data, file, ensure_ascii=False, indent=2, allow_nan=False)
            file.write("\n")
            file.flush()
            os.fsync(file.fileno())
        pending.rename(target)
    except Exception:
        pending.unlink(missing_ok=True)
        raise
    return data
