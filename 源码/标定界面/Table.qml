import QtQuick
import "../抓球源码/qml" as G

Shell {
    id: win
    title: "台面标定"
    readonly property var d: stateData
    Shortcut { sequence:"Esc"; autoRepeat:false; onActivated:desk.action("pause") }
    Shortcut {
        sequence:"Return"; autoRepeat:false
        enabled:!win.d.busy && win.d.go.enabled && (!win.activeFocusItem || win.activeFocusItem===win.sheet || win.activeFocusItem===win.contentItem)
        onActivated:desk.action("go")
    }

    Item {
        id:top
        x:24; y:15; width:parent.width-48; height:48
        G.Type {
            height:parent.height
            text:"FF-Camera     ·     YOLO26     ·     置信度 " + win.d.confidence
            color:"#f1f7ff"; font.weight:520
        }
        Row {
            anchors.right:parent.right; anchors.verticalCenter:parent.verticalCenter; spacing:9
            Tool {control:"heightFolder"; icon:"logs"}
            Tool {control:"files"; icon:"logs"}
            Tool {control:"check"; icon:"refresh"}
        }
    }

    Item {
        id:area
        anchors {left:parent.left; right:parent.right; top:top.bottom; bottom:controls.top;
                 leftMargin:18; rightMargin:18; topMargin:14; bottomMargin:14}
        G.Plate {
            frostedBackground:softPaper
            id:side
            anchors {top:parent.top; bottom:parent.bottom; right:parent.right}
            width:Math.min(432, Math.max(390, area.width*.30))
            Column {
                id:form
                x:21; y:18; width:parent.width-42; spacing:10
                Item {
                    width:parent.width; height:29
                    G.Type {height:parent.height; text:"棋盘格标定"; font.pixelSize:19; font.weight:640}
                    G.Type {
                        anchors.right:parent.right; height:parent.height
                        text:win.d.status.text; color:win.d.status.fg; font.weight:600
                    }
                }
                G.Type {text:"9 × 6 个内角点    ·    边长 25 mm    ·    左下为原点"; color:"#455e7e"; font.pixelSize:13}
                Action {control:"go"; width:parent.width; height:43; kind:"blue"; icon:"target"; size:16}
                Action {control:"reuse"; width:parent.width; height:36; kind:"quiet"; icon:"refresh"}
                Rectangle {width:parent.width; height:1; color:"#230e3867"}
                Column {
                    width:parent.width
                    Metric {width:parent.width; label:"已检测角点"; value:win.d.count.text}
                    Metric {width:parent.width; label:"拟合均方根误差"; value:win.d.rms.text}
                    Metric {width:parent.width; label:"最大拟合误差"; value:win.d.peak.text}
                }
                G.Type {width:parent.width; text:win.d.hint.text; color:win.d.hint.fg; font.pixelSize:13; wrapMode:Text.Wrap; lineHeight:1.15}
            }
            Rectangle {
                anchors {left:form.left; right:form.right; top:form.bottom; topMargin:16}
                height:1; color:"#230e3867"
            }
            Item {
                anchors {left:form.left; right:form.right; top:form.bottom; topMargin:31; bottom:parent.bottom; bottomMargin:18}
                G.Type {id:loadHead; text:"三指加载"; font.pixelSize:19; font.weight:640}
                Segment {
                    id:choices
                    anchors {left:parent.left; right:parent.right; top:loadHead.bottom; topMargin:12}
                    selected:win.d.selected; options:win.d.balls
                }
                Row {
                    id:loading
                    anchors {left:parent.left; right:parent.right; top:choices.bottom; topMargin:12}
                    spacing:10
                    Action {control:"home"; icon:"home"; width:(parent.width-10)/2; height:41; kind:enabled && !win.d.start.enabled ? "blue":"quiet"}
                    Action {control:"start"; icon:"play"; width:(parent.width-10)/2; height:41; kind:"blue"}
                }
                G.Type {
                    id:gripNotice
                    anchors {left:parent.left; right:parent.right; top:loading.bottom; topMargin:12}
                    text:win.d.gripStatus; color:win.d.gripNote.fg
                    font.pixelSize:13; lineHeight:1.18; wrapMode:Text.Wrap
                }
                Details {
                    anchors {left:parent.left; right:parent.right; top:gripNotice.bottom; topMargin:5}
                    details:win.d.busy ? "" : win.d.details
                }
            }
        }

        Item {
            anchors {left:parent.left; top:parent.top; bottom:parent.bottom; right:side.left; rightMargin:14}
            G.Plate {
                frostedBackground:softPaper
                anchors {left:parent.left; right:parent.right; top:parent.top; bottom:heights.top; bottomMargin:14}
                coating:"#bafbfdff"
                Item {
                    id:header
                    anchors {top:parent.top; left:parent.left; right:parent.right; leftMargin:21; rightMargin:21}
                    height:51
                    G.Mark {icon:"camera"; width:21; anchors.verticalCenter:parent.verticalCenter}
                    G.Type {x:29; height:parent.height; text:"实时识别"; font.pixelSize:18; font.weight:620}
                    G.Type {
                        anchors.right:parent.right; height:parent.height; text:win.d.fps.text
                        color:win.d.dot.fg; font.pixelSize:13; font.weight:535
                    }
                }
                Monitor {
                    anchors {left:parent.left; right:parent.right; top:header.bottom; bottom:readout.top; leftMargin:12; rightMargin:12}
                    channel:"live"; crosshair:win.d.calibrated
                    placeholder:win.d.frame ? "" : win.d.cameraMessage.includes("正在加载") ? "正在连接相机…" : "无实时画面"
                }
                Item {
                    id:readout
                    anchors {left:header.left; right:header.right; bottom:parent.bottom}
                    height:54
                    G.Type {
                        height:parent.height; anchors {left:parent.left; right:grid.left; rightMargin:12}
                        text:win.d.frame ? win.d.coords.text : "台面坐标"; color:win.d.coords.fg; font.weight:520
                    }
                    GridSwitch {id:grid; anchors.right:parent.right; anchors.verticalCenter:parent.verticalCenter; control:"toggle"}
                }
            }
            Row {
                id:heights
                anchors {left:parent.left; right:parent.right; bottom:parent.bottom}
                height:135; spacing:12
                Repeater {
                    model:win.d.balls
                    delegate:G.Plate {
                        frostedBackground:softPaper
                        id:card
                        required property string modelData
                        width:(heights.width-24)/3; height:heights.height; radius:23; coating:"#befbfeff"
                        Image {
                            x:17; y:17; width:36; height:36; sourceSize:Qt.size(108,108)
                            source:"../抓球源码/qml/"+card.modelData+".svg"
                        }
                        G.Type {
                            x:63; y:10; height:26; font.pixelSize:17; font.weight:620
                            text:win.d[card.modelData].text
                        }
                        G.Type {
                            x:63; y:36; height:23; font.pixelSize:14; font.weight:550
                            text:"Z   "+win.d["height_"+card.modelData].text
                            color:win.d["height_"+card.modelData].fg
                        }
                        Action {
                            x:13; width:parent.width-26; height:38
                            anchors.bottom:parent.bottom; anchors.bottomMargin:15
                            control:"record_"+card.modelData; icon:"pin"; kind:"quiet"
                        }
                    }
                }
            }
        }
    }

    G.Plate {
        frostedBackground:softPaper
        id:controls
        x:18; width:parent.width-36; anchors.bottom:parent.bottom; anchors.bottomMargin:15
        height:Math.max(80, notice.height+26); coating:"#cafbfeff"
        G.Mark {x:20; anchors.verticalCenter:parent.verticalCenter; icon:"info"; width:23; ink:win.d.heightNote.fg}
        Column {
            id:notice
            anchors {left:parent.left; leftMargin:56; right:buttons.left; rightMargin:18; verticalCenter:parent.verticalCenter}
            spacing:4
            G.Type {
                width:parent.width; font.weight:560; wrapMode:Text.Wrap
                text:win.d.frame || win.d.cameraMessage.includes("正在加载") ? "末端抓取高度" : win.d.cameraMessage
                color:win.d.frame || win.d.cameraMessage.includes("正在加载") ? "#183451" : "#ba291f"
            }
            G.Type {width:parent.width; text:win.d.heightStatus; color:win.d.heightNote.fg; wrapMode:Text.Wrap; font.pixelSize:13}
        }
        Row {
            id:buttons; anchors {right:parent.right; rightMargin:19; verticalCenter:parent.verticalCenter}
            spacing:10
            Action {control:"pause"; text:info.text+"  Esc"; width:144; height:43}
            Action {control:"resume"; icon:"play"; kind:"quiet"; width:128; height:43}
            Action {
                control:"end"; width:135; height:43; kind:"plain"
                ink:enabled ? "#b61624":"#ab5660"; text:"■  "+info.text
                Rectangle {
                    anchors.fill:parent; radius:height/2
                    color:parent.enabled ? "#49ff4345":"#1ff56969"
                }
            }
        }
    }
}
