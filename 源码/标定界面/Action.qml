import QtQuick
import "../抓球源码/qml" as G

G.Pill {
    id: button
    required property string control
    readonly property var info: desk.ui[control]
    readonly property bool manual: ["home", "start", "resume"].includes(control)
    objectName: control
    text: info.text
    visible: info.visible
    enabled: info.enabled
    activeFocusOnTab: !manual && enabled
    onClicked: desk.action(control)
    Keys.onPressed: e => {
        if (!manual && [Qt.Key_Return, Qt.Key_Enter, Qt.Key_Space].includes(e.key)) {
            e.accepted = true
            if (!e.isAutoRepeat && enabled) clicked()
        }
    }
    Rectangle {
        anchors.fill: parent; anchors.margins: -2; color:"transparent"
        border.color:"#448fff"; border.width:2; radius:height/2
        visible: button.activeFocus
    }
}
