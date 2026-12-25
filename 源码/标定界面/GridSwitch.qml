import QtQuick
import "../抓球源码/qml" as G

Item {
    id: toggle
    required property string control
    objectName: control
    readonly property bool checked: desk.ui.grid
    enabled: desk.ui[control].enabled
    opacity: enabled ? 1 : .53
    height:34; width:title.width+54
    Accessible.role:Accessible.CheckBox; Accessible.checked:checked; Accessible.name:title.text
    Accessible.onToggleAction: if (enabled) desk.action(control)
    activeFocusOnTab:enabled
    Keys.onSpacePressed: e => { if (!e.isAutoRepeat) desk.action(control) }
    G.Type {
        id:title; height:parent.height; text:desk.ui[toggle.control].text
        font.pixelSize:13; font.weight:510
    }
    Rectangle {
        anchors.verticalCenter:parent.verticalCenter; anchors.right:parent.right
        width:44; height:26; radius:13
        color:toggle.checked ? "#32c86a" : "#a2afc3"
        border.color:toggle.activeFocus ? "#1682ff":"transparent"
        Behavior on color {ColorAnimation { duration:110 }}
        Rectangle {
            x:toggle.checked ? parent.width-width-2 : 2; y:2
            width:22; height:22; radius:11; color:"white"
            scale:hit.pressed ? .94 : hit.containsMouse ? 1.05 : 1
            Behavior on x {NumberAnimation {duration:170; easing.type:Easing.OutCubic}}
            Behavior on scale {NumberAnimation {duration:110; easing.type:Easing.OutQuad}}
        }
    }
    MouseArea {
        id:hit; anchors.fill:parent; hoverEnabled:true; cursorShape:Qt.PointingHandCursor
        onClicked:desk.action(toggle.control)
    }
}
