import QtQuick
ShaderEffect {
    id: lens
    property Item source: paper
    property color coating: "#c9fcfdff"
    property real radius: 28
    property real power: 1.35
    property real frost: 14
    property real over: 0
    property real push: 0
    property real glow: 0.48
    property point contact: Qt.point(.30,.30)
    readonly property size surface: Qt.size(width,height)
    // 基于场景坐标映射，移动和缩放时材质与背后的纹理保持对齐。
    readonly property vector4d area: {
        let trigger = source.width+source.height
        for (let item=lens; item; item=item.parent)
            trigger += item.x+item.y+item.width+item.height+item.scale
        const at = mapToItem(source,0,0,width,height)
        return Qt.vector4d(at.x / Math.max(1,source.width), at.y / Math.max(1,source.height),
                           at.width / Math.max(1,source.width), at.height / Math.max(1,source.height))
    }
    fragmentShader: "glass.frag.qsb"
}
