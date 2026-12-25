"""两个标定应用的多分辨率 Windows 图标。"""
from pathlib import Path
from struct import pack
import sys
from PySide6.QtCore import QBuffer, QIODevice, Qt
from PySide6.QtGui import QImage, QPainter
from PySide6.QtSvg import QSvgRenderer


def compile_icon(source, output):
    svg = QSvgRenderer(str(source))
    if not svg.isValid():
        raise ValueError(source)
    image = QImage(1024, 1024, QImage.Format_ARGB32_Premultiplied)
    image.fill(Qt.transparent)
    with QPainter(image) as painter:
        svg.render(painter)
    sizes = [16, 20, 24, 28, 32, 36, 40, 48, 60, 64, 72, 96, 128, 256]
    entries = bytearray(pack("<HHH", 0, 1, len(sizes)))
    frames = bytearray()
    for size in sizes:
        frame = image.scaled(size, size, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        data = QBuffer()
        if not data.open(QIODevice.WriteOnly) or not frame.save(data, "PNG"):
            raise ValueError("图标编码失败")
        offset = 6 + len(sizes) * 16 + len(frames)
        entries.extend(pack("<BBBBHHII", size % 256, size % 256, 0, 0, 1, 32, data.size(), offset))
        frames.extend(bytes(data.data()))
    output.write_bytes(entries + frames)


if __name__ == "__main__":
    for name in sys.argv[1:] or ("board", "table"):
        path = Path(__file__).with_name(name + ".svg")
        compile_icon(path, path.with_suffix(".ico"))
