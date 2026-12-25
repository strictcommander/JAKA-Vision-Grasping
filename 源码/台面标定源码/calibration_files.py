"""棋盘格和机械臂联合标定共用的单组存储。三球参数和初始位单独保存。"""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re


STAMP = re.compile(r"[0-9]{8}_[0-9]{6}_[0-9]{6}")
DRAFT = re.compile(r"draft_[0-9]{6}\.json")
PHOTO = re.compile(r"grid_[0-9]{6}\.png")
BOARDS = ("calibration.yaml", "board_calibrated.png")


def _plain(path):
    if path.is_symlink() or path.is_junction():
        raise ValueError(f"标定路径包含链接，未替换文件。{path}")
    return path


@contextmanager
def writing(root):
    """三个程序互斥发布。Windows 在进程退出时也会释放临时锁。"""
    root = _plain(Path(root))
    root.mkdir(parents=True, exist_ok=True)
    lock = root / ".calibration.lock"
    try:
        fd = os.open(lock, os.O_CREAT | os.O_EXCL | os.O_RDWR | os.O_TEMPORARY)
    except FileExistsError as exc:
        raise ValueError("另一窗口正在保存标定，请重新读取。") from exc
    try:
        yield
    finally:
        os.close(fd)


def _groups(root):
    if _plain(root).is_dir():
        for path in root.iterdir():
            if STAMP.fullmatch(path.name) and _plain(path).is_dir():
                yield path


def boards(root):
    return [p for p in _groups(root) if _plain(p / BOARDS[0]).is_file()]


def latest_record(parent, *, verified_only=False):
    _plain(parent.parent)
    return max((p for folder in _groups(parent) for p in folder.iterdir()
                if (p.name == "result.json" or not verified_only and DRAFT.fullmatch(p.name))
                and _plain(p).is_file()), default=None)


def obsolete(root):
    """只列出程序生成的旧文件，不递归删除目录，不涉及另存的实测照片。"""
    root = _plain(Path(root))
    planes = boards(root)
    current = max(planes)
    joint = _plain(root / "联合标定")
    keep = set()
    # 重新对点期间仅保留一份可恢复的草稿和最新的正式结果。
    for official in (False, True):
        path = latest_record(joint / current.name, verified_only=official)
        if path is None or path in keep:
            continue
        data = json.loads(path.read_text(encoding="utf-8"))
        expected = ("verified", "confirmed_over_limit") if path.name == "result.json" else ("draft",)
        if data["calibration"] != current.name or data["status"] not in expected:
            raise ValueError("当前联合标定与棋盘格不匹配，未清理。")
        keep.add(path)
        if data["photo"]:
            if not PHOTO.fullmatch(data["photo"]):
                raise ValueError("联合标定照片名称异常，未清理。")
            photo = _plain(path.parent / data["photo"])
            if not photo.is_file():
                raise ValueError("当前联合标定缺少原图，未清理。")
            keep.add(photo)
    old = []
    for plane in planes:
        if plane != current:
            old.extend(_plain(plane / f) for f in BOARDS if (plane / f).is_file())
    for source in _groups(joint):
        for folder in _groups(source):
            for path in folder.iterdir():
                if (path not in keep and (path.name == "result.json" or DRAFT.fullmatch(path.name)
                        or PHOTO.fullmatch(path.name)) and _plain(path).is_file()):
                    old.append(path)
    return sorted(old)


def compact(root):
    """在写入锁内、完整发布后调用。仅移除白名单内的旧文件和因此变空的目录。"""
    root = Path(root)
    paths = obsolete(root)
    folders = {p.parent for p in paths}
    folders.update(p.parent.parent for p in paths if p.parent.parent.parent == root / "联合标定")
    for path in paths:
        path.unlink()
    for folder in sorted(folders, key=lambda p: -len(p.parts)):
        if not any(_plain(folder).iterdir()):
            folder.rmdir()
    return len(paths)
