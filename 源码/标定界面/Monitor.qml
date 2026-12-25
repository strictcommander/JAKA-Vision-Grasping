import QtQuick
import Calibration 1.0
import "../抓球源码/qml" as G

Item {
    id: frame
    required property string channel
    property bool crosshair: false
    property string placeholder: ""
    property bool frosted: placeholder.length>0
    G.Glass {
        fragmentShader: Qt.resolvedUrl("../抓球源码/qml/glass.frag.qsb")
        anchors.fill:parent; radius:18; power:.24
        visible:!frame.frosted
        source:paper; coating:"#ad08182f"; frost:13; glow:.08
    }
    Surface {
        objectName:frame.channel; anchors.fill:parent
        function resizeView() { desk.resizeView(frame.channel) }
        onWidthChanged: Qt.callLater(resizeView)
        onHeightChanged: Qt.callLater(resizeView)
    }
    Row {
        objectName:"cameraPlaceholder"
        visible:frame.placeholder.length>0
        anchors.centerIn:parent; spacing:11
        G.Mark {icon:"camera"; width:23; ink:"white"; anchors.verticalCenter:parent.verticalCenter}
        G.Type {text:frame.placeholder; font.pixelSize:16; color:"white"}
    }
    MouseArea {
        anchors.fill:parent; hoverEnabled:true
        cursorShape:frame.crosshair ? Qt.CrossCursor : Qt.ArrowCursor
        onPositionChanged: e => desk.pointer(frame.channel,"move",e.x,e.y)
        onExited:desk.pointer(frame.channel,"leave",0,0)
        onPressed: e => { if (frame.channel==="pointImage") desk.pointer(frame.channel,"click",e.x,e.y) }
    }
}
