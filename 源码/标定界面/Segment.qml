import QtQuick
import "../抓球源码/qml" as G

Rectangle {
    id: group
    required property var options
    required property int selected
    property bool dark: false
    property real gap: 4
    readonly property real part: (width-2*gap)/options.length
    height: 42; radius: height/2
    color: dark ? "#3c0c2244" : "#19244574"
    border.color: dark ? "#5bffffff" : "#17ffffff"
    Rectangle {
        visible: group.selected >= 0
        width: group.part; height: parent.height-2*group.gap
        x: group.gap+Math.max(0, group.selected)*group.part; y: group.gap
        color: "#faffffff"; radius: height/2
        Behavior on x { NumberAnimation { duration:220; easing.type:Easing.OutQuad } }
    }
    Repeater {
        model: group.options
        delegate: Item {
            id: tab
            required property int index
            required property string modelData
            readonly property var info: desk.ui[modelData]
            objectName: modelData
            width: group.part; height: parent.height
            x: group.gap+index*group.part
            enabled: info.enabled; activeFocusOnTab: enabled
            Accessible.role: Accessible.PageTab
            Accessible.name: info.text; Accessible.selected: index===group.selected
            Accessible.onPressAction: if (enabled) desk.action(modelData)
            Keys.onPressed: e => {
                if ([Qt.Key_Space, Qt.Key_Return, Qt.Key_Enter].includes(e.key)) {
                    if (!e.isAutoRepeat) desk.action(modelData)
                    e.accepted = true
                }
            }
            Rectangle {
                anchors.fill:parent; anchors.topMargin:4; anchors.bottomMargin:4
                radius:height/2
                color: group.dark ? "#32ffffff" : "#5dffffff"
                opacity: (hit.containsMouse || tab.activeFocus) && tab.index!==group.selected ? 1 : 0
                Behavior on opacity { NumberAnimation {duration:110; easing.type:Easing.OutQuad} }
            }
            G.Type {
                anchors.centerIn:parent
                text:tab.info.text
                font.pixelSize:14; font.weight:tab.index===group.selected ? 640 : 520
                color:tab.index===group.selected ? "#0074ea" : group.dark ? (tab.enabled ? "#ffffff" : "#a1bddb")
                    : tab.enabled ? "#203d60" : "#74869a"
            }
            MouseArea {
                id:hit; anchors.fill:parent
                hoverEnabled:true; cursorShape:Qt.PointingHandCursor
                onClicked:desk.action(tab.modelData)
            }
        }
    }
}
