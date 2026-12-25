import QtQuick
import "../抓球源码/qml" as G

Item {
    id: more
    required property string details
    property bool expanded:false
    visible:details.length>0
    height:visible ? line.height+(expanded ? body.implicitHeight+4:0) : 0
    clip:true
    Behavior on height { NumberAnimation { duration:180; easing.type:Easing.OutCubic } }
    onDetailsChanged:expanded=false
    Item {
        id:line; width:parent.width; height:28
        activeFocusOnTab:more.visible
        Keys.onSpacePressed:e=>{if(!e.isAutoRepeat) more.expanded=!more.expanded}
        Accessible.role:Accessible.Button; Accessible.name:"其他信息"
        Accessible.onPressAction:more.expanded=!more.expanded
        G.Type {
            height:parent.height; text:"其他信息"; font.pixelSize:13; font.weight:550
            color:hit.containsMouse || line.activeFocus ? "#0075ee":"#3f5c7b"
            Behavior on color { ColorAnimation { duration:110 } }
        }
        G.Mark {
            icon:"chevron"; x:59; width:16; anchors.verticalCenter:parent.verticalCenter
            rotation:more.expanded ? 180:0
            Behavior on rotation { NumberAnimation { duration:155; easing.type:Easing.OutQuad } }
        }
        MouseArea {
            id:hit; anchors.fill:parent; hoverEnabled:true; cursorShape:Qt.PointingHandCursor
            onClicked:more.expanded=!more.expanded
        }
    }
    G.Type {
        id:body; anchors.top:line.bottom; width:parent.width; text:more.details
        font.pixelSize:13; color:"#374e69"; wrapMode:Text.Wrap; lineHeight:1.12
    }
}
