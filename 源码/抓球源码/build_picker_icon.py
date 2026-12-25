from pathlib import Path
from struct import pack
from PySide6.QtCore import QBuffer,QIODevice,Qt
from PySide6.QtGui import QImage,QPainter
from PySide6.QtSvg import QSvgRenderer

def compile_icon(folder):
    # 从界面的矢量标志生成各档尺寸，任务栏缩放时取最接近的原图。
    svg = QSvgRenderer(str(folder / "picker.svg"))
    if not svg.isValid():
        raise ValueError("图标无法加载")
    sizes = (16,20,24,28,32,36,40,48,60,64,72,96,128,256)
    source = QImage(1024,1024,QImage.Format_ARGB32_Premultiplied)
    source.fill(Qt.transparent)
    with QPainter(source) as painter:
        painter.setRenderHint(QPainter.Antialiasing)
        svg.render(painter)
    entries = bytearray(pack("<HHH",0,1,len(sizes)))
    payload = bytearray()
    for size in sizes:
        icon = source.scaled(size,size,Qt.KeepAspectRatio,Qt.SmoothTransformation)
        data = QBuffer()
        if not data.open(QIODevice.WriteOnly) or not icon.save(data,"PNG"):
            raise RuntimeError("图标编码失败")
        offset = 6 + len(sizes)*16 + len(payload)
        entries.extend(pack("<BBBBHHII",size%256,size%256,0,0,1,32,data.size(),offset))
        payload.extend(bytes(data.data()))
    (folder / "picker.ico").write_bytes(entries+payload)

if __name__ == "__main__":
    compile_icon(Path(__file__).resolve().parent / "qml")
