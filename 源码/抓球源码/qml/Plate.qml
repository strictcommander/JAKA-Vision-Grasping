import QtQuick
Item {
    id: panel
    property real radius: 27
    property color coating: "#d3fbfdff"
    property Item frostedBackground
    Rectangle {
        x: 1; y: 5; width: parent.width-2; height: parent.height
        radius: panel.radius
        color: "#12224b85"
    }
    Glass {
        anchors.fill: parent; radius: panel.radius; coating: panel.coating
        source: panel.frostedBackground || paper
        frost: panel.frostedBackground ? 0 : 14
    }
}
