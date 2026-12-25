"""在 Windows 上运行离线测试，拦截真实相机、网络连接和设备库加载。"""
import gc
from pathlib import Path
import os
import sys
import unittest
from unittest.mock import patch

import cv2


def offline_only(event, args):
    if event == "socket.connect":
        raise AssertionError("离线测试禁止连接网络")
    if event == "ctypes.dlopen" and args[0] is not None:
        if Path(args[0]).stem.lower() in {"jakaapi", "dexhand", "zlgcan", "usbcanfd"}:
            raise AssertionError("离线测试禁止加载设备库")


def no_camera(*args, **kwargs):
    raise AssertionError("离线测试禁止访问相机")


class ModuleTests(unittest.TestSuite):
    def run(self, result, debug=False):
        # Tk 控件的循环引用只能在创建它们的主线程释放。工作线程退出后再统一回收。
        gc.disable()
        try:
            return super().run(result, debug)
        finally:
            gc.collect()
            gc.enable()


def main():
    os.environ.pop("JAKA_IP", None)
    sys.addaudithook(offline_only)
    source = Path(__file__).resolve().parent / "源码"
    paths = [source / name for name in ("台面标定源码", "联合标定源码", "一体标定源码", "抓球源码")]
    sys.path[:0] = [str(p) for p in paths]
    with patch.object(cv2, "VideoCapture", no_camera), \
            patch.object(cv2.videoio_registry, "enumerateDevices", no_camera):
        suite = unittest.TestSuite()
        for path in paths:
            modules = sorted(path.glob("test_*.py"))
            if not modules:
                raise RuntimeError(f"未找到测试：{path.name}")
            for module in modules:
                tests = unittest.defaultTestLoader.loadTestsFromName(module.stem)
                suite.addTest(ModuleTests(tests))
        result = unittest.TextTestRunner().run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
