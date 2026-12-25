import QtQuick
import "../抓球源码/qml" as G
Item {
    required property string label
    required property string value
    property color ink: "#172e4c"
    implicitHeight: 29
    G.Type { height:parent.height; text:parent.label; color:"#4d6481" }
    G.Type {
        anchors.right:parent.right; height:parent.height; text:parent.value
        font.weight:580; color:parent.ink
    }
}
