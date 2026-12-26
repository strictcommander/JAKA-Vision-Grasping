import QtQuick
Plate {
    id: side
    property var dataView:board.display
    coating:"#c2fbfcff"
    Item {
        id:top
        anchors {left:parent.left; right:parent.right; top:parent.top; margins:20; topMargin:16}
        height:132
        Type { text:"初始位置";font.pixelSize:19;font.weight:640; height:33 }
        Pill {
            anchors.right:parent.right; objectName:"record"
            width:153; height:34; size:13
            text:"记录当前初始位"; icon:"pin"
            enabled:side.dataView.record.enabled; onClicked:board.action("record")
        }
        Type {
            y:40; text:side.dataView.xyz.text || "—"; font.pixelSize:16; font.weight:565
            width:parent.width; fontSizeMode:Text.HorizontalFit; minimumPixelSize:13
        }
        Type {
            y:65; text:side.dataView.rpy.text || "—"; font.pixelSize:13; color:"#536782"
            width:parent.width; fontSizeMode:Text.HorizontalFit; minimumPixelSize:11
        }
        Pill {
            objectName:"go_home"; width:parent.width; height:37
            anchors.bottom:parent.bottom
            kind:"quiet"; icon:"home"; text:"回到初始位置"; enabled:side.dataView.go_home.enabled
            onClicked:board.action("go_home")
        }
    }
    Rectangle {anchors.top:top.bottom; anchors.topMargin:12; x:20;width:parent.width-40;height:1;color:"#1a223c64"}
    Speeds {
        anchors { top:top.bottom; bottom:lower.top; topMargin:25; bottomMargin:13; left:top.left;right:top.right }
    }
    Column {
        id:lower
        anchors {left:top.left;right:top.right;bottom:parent.bottom;bottomMargin:16}
        spacing:5
        Rectangle {height:1; width:parent.width; color:"#1a223c64"}
        Item {width:1; height:2}
        Type {
            objectName:"precheckNotice"
            visible:!side.dataView.precheck.active
            width:parent.width; wrapMode:Text.Wrap
            font.pixelSize:14; font.weight:560; color:"#80510d"
            text:"运动前检查会张开三指，机械臂不动"
        }
        Item {
            id: progress
            property var step: side.dataView.precheck
            visible:step.active
            objectName:"checkProgress"
            width:parent.width; height:28
            Accessible.role:Accessible.ProgressBar
            Accessible.name:caption.text + " " + counter.text
            Type {
                id:caption; objectName:"checkCaption"
                anchors {left:parent.left; right:counter.left; rightMargin:6}
                height:20; font.pixelSize:14; font.weight:560; color:"#174779"
                fontSizeMode:Text.HorizontalFit; minimumPixelSize:11
                text:progress.step.label
            }
            Type {
                id:counter; anchors.right:parent.right
                objectName:"checkCount"
                height:20; font.pixelSize:13; font.weight:600; color:"#1763b5"
                text:progress.step.total ? progress.step.done+" / "+progress.step.total : "准备中"
            }
            Rectangle {
                width:parent.width; height:5; radius:2.5
                anchors.bottom:parent.bottom; color:"#251a578b"
                Rectangle {
                    objectName:"checkBar"; height:parent.height; radius:parent.radius
                    width:progress.step.total ? parent.width*progress.step.done/progress.step.total : 0
                    color:"#1174dd"
                    Behavior on width {NumberAnimation {duration:140; easing.type:Easing.OutCubic}}
                }
            }
        }
        Row {
            width:parent.width; spacing:10
            Pill {
                width:(parent.width-parent.spacing)/2; height:44
                kind:"quiet"; text:"运动前检查"; icon:"hand"; size:16
                objectName:"precheck_btn"; enabled:side.dataView.precheck_btn.enabled
                onClicked:board.action("precheck_btn")
            }
            Pill {
                width:(parent.width-parent.spacing)/2; height:44
                kind:"blue"; text:"自动抓取"; icon:"play"; size:16
                objectName:"auto_btn"; enabled:side.dataView.auto_btn.enabled
                onClicked:board.action("auto_btn")
            }
        }
        Type {
            objectName:"prep_note"
            width:parent.width; wrapMode:Text.Wrap
            font.pixelSize:13; color:side.dataView.prep_note.fg
            text:side.dataView.prep_note.text
        }
        Rectangle {
            id:confirm
            objectName:"arm_check"; width:parent.width; height:58; radius:17
            enabled: side.dataView.arm_check.enabled
            color:side.dataView.ready ? "#acdcf7eb" : "#e9fff3df"
            Behavior on color { ColorAnimation {duration:160} }
            Accessible.role:Accessible.CheckBox; Accessible.checked:side.dataView.ready
            Accessible.name:confirmText.text
            Rectangle {
                width:23;height:width;radius:8;x:14;anchors.verticalCenter:parent.verticalCenter
                color:side.dataView.ready ? "#078358" : "#8cffffff"
                border.color:side.dataView.ready ? color : confirm.enabled ? "#b47930" : "#acaba5"
                border.width: 1.3
                Mark {anchors.centerIn:parent; width:20; icon:"check";ink:"white";visible:side.dataView.ready}
                scale: confirmMouse.pressed ? .84 : 1
                Behavior on scale {SpringAnimation {spring:5; damping:.42}}
            }
            Type {
                id:confirmText; objectName:"readyLabel"
                x:49; anchors.verticalCenter:parent.verticalCenter
                font.pixelSize:16; font.weight:600
                text:"我准备好了！"
                color:side.dataView.ready ? "#065f43" : "#734308"
            }
            MouseArea {
                id:confirmMouse; anchors.fill:parent;cursorShape:Qt.PointingHandCursor
                onClicked:board.action("arm_check")
            }
        }
    }
}
