import QtQuick
Item {
    id: b
    property string text
    property string kind: "plain"
    property string icon: ""
    property real size: 14
    property color ink: kind==="danger" ? (enabled ? "white" : "#ae555c") :
                        !enabled ? "#637ca0" : kind==="blue" ? "white" :
                        kind==="plain" ? "#182d4a" : "#0066dc"
    property bool solid: kind==="blue" || kind==="danger"
    property real pressure: hit.pressed && hit.containsMouse ? 1 : 0
    property real hovering: hit.containsMouse && b.enabled ? 1 : 0
    signal clicked()
    implicitWidth: row.width+34
    implicitHeight: 40
    Accessible.role: Accessible.Button
    Accessible.name: text
    Accessible.onPressAction: if(enabled) clicked()
    Behavior on pressure { SpringAnimation {spring: 5; damping: .35; epsilon: .002} }
    Behavior on hovering { NumberAnimation { duration: 155; easing.type: Easing.OutQuad } }
    Item {
        anchors.fill: parent
        scale: 1 + b.hovering*.018 - b.pressure*.04
        Rectangle {
            anchors.fill: parent; anchors.topMargin: 2; anchors.bottomMargin: -2
            radius: height/2
            color: b.enabled && b.solid ? "#20125abb" : "#0e235280"
        }
        Glass {
            anchors.fill: parent; radius: height/2
            coating: b.kind==="toolbar" ? "#55254061" :
                     b.kind==="danger" ? (b.enabled ? "#fbf63342" : "#e1ffebea") :
                     !b.enabled ? "#c6e2eaf5" : b.kind==="blue" ? "#fd0075fb" :
                     b.kind==="quiet" ? "#cbe9f3ff" : "#afffffff"
            contact: Qt.point(hit.mouseX/Math.max(1,width),hit.mouseY/Math.max(1,height))
            push: b.pressure; over: b.hovering; frost: 5
            glow: b.solid ? .32 : .75
            power: b.solid ? .78 : 1.2
        }
        Row {
            id: row
            anchors.centerIn: parent
            spacing: 6
            Mark {
                anchors.verticalCenter: parent.verticalCenter
                visible: b.icon.length>0
                icon: b.icon; ink: b.ink; width: b.size*1.24
            }
            Rectangle {
                width: 11; height: 11; radius: 3
                anchors.verticalCenter: parent.verticalCenter
                visible: b.kind==="danger"; color: b.ink
            }
            Type {
                text: b.text; color: b.ink
                font.pixelSize: b.size; font.weight: b.solid ? 620 : 525
            }
            Rectangle {
                visible: b.kind==="danger"; anchors.verticalCenter: parent.verticalCenter
                radius: 5; width: 34; height: 21
                border.width: 1; color: "transparent"; border.color: b.enabled ? "#aaffffff" : "#4bab3940"
                Type { anchors.centerIn: parent; text: "Esc"; font.pixelSize:12; color:b.ink }
            }
        }
    }
    MouseArea {
        id: hit
        anchors.fill: parent; hoverEnabled: true; cursorShape: Qt.PointingHandCursor
        onClicked: if(containsMouse && b.enabled) b.clicked()
    }
}
