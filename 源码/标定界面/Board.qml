import QtQuick
import "../抓球源码/qml" as G

Shell {
    id: win
    title: "棋盘格与机械臂标定"
    readonly property var d: stateData

    Item {
        id:head
        x:21; y:15; height:48; width:parent.width-42
        Segment {
            anchors.verticalCenter:parent.verticalCenter
            width:450; height:46; steps:true
            options:["tab0","tab1","tab2"]; selected:win.d.page
        }
        Row {
            spacing:9; anchors.verticalCenter:parent.verticalCenter; anchors.right:parent.right
            Tool {control:"new_btn"; icon:"target"}
            Tool {control:"open_btn"; icon:"logs"}
            Tool {control:"reload_btn"; icon:"refresh"}
        }
    }

    Item {
        id:area
        anchors {left:parent.left; right:parent.right; top:head.bottom; bottom:parent.bottom;
                 leftMargin:18; rightMargin:18; topMargin:14; bottomMargin:16}
        readonly property real sideWidth: Math.min(430, Math.max(390, width*.30))
        Item {
            anchors.fill:parent; visible:win.d.page===0
            G.Plate {
                frostedBackground:softPaper
                id:boardPanel
                anchors {left:parent.left; right:calibration.left; rightMargin:14; top:parent.top; bottom:parent.bottom}
                coating:"#bafbfdff"
                Item {
                    id:legend
                    anchors {left:parent.left; right:parent.right; leftMargin:21; rightMargin:21}
                    height:58
                    G.Mark {anchors.verticalCenter:parent.verticalCenter; icon:"camera"; width:22}
                    G.Type {
                        x:31; height:parent.height; text:win.d.source_name.text; font.pixelSize:18; font.weight:620
                    }
                    GridSwitch {control:"check_grid"; anchors.right:parent.right; anchors.verticalCenter:parent.verticalCenter}
                }
                Monitor {
                    channel:"boardImage"; crosshair:win.d.saved
                    frosted:win.d.waiting || (!win.d.camera && !win.d.saved)
                    placeholder:win.d.waiting ? "正在连接 FF-Camera…" : ""
                    anchors {left:parent.left; right:parent.right; leftMargin:12; rightMargin:12; top:legend.bottom; bottom:coord.top}
                }
                G.Type {
                    id:coord; height:Math.max(58, implicitHeight+25)
                    anchors {left:legend.left; right:legend.right; bottom:parent.bottom}
                    text:win.d.readout.text; wrapMode:Text.Wrap; font.weight:510
                }
            }
            G.Plate {
                frostedBackground:softPaper
                id:calibration
                width:area.sideWidth
                anchors {top:parent.top; bottom:parent.bottom; right:parent.right}
                Column {
                    x:22; y:23; width:parent.width-44; spacing:14
                    G.Type {text:"台面坐标系"; font.pixelSize:20; font.weight:630}
                    Column {
                        width:parent.width
                        Metric {width:parent.width; label:"内角点"; value:win.d.points}
                        Metric {width:parent.width; label:"方格边长"; value:win.d.pitch}
                        Metric {width:parent.width; label:"坐标原点"; value:"左下内角点"}
                        Metric {width:parent.width; label:"正方向"; value:"X 向右    Y 向上"}
                    }
                    Action {control:"live_btn"; icon:"camera"; width:parent.width; kind:"quiet"}
                    Action {control:"cal_btn"; icon:"target"; width:parent.width; kind:"blue"; size:16; height:46}
                    G.Type {
                        width:parent.width; text:"重标成功后覆盖旧标定，需要重新对点。三球抓取参数不变。"
                        color:"#8a4a00"; wrapMode:Text.Wrap; font.pixelSize:13; lineHeight:1.18
                    }
                    Rectangle {width:parent.width; height:1; color:"#2716355b"}
                    G.Type {
                        text:win.d.board_state.text; color:win.d.board_state.fg; font.pixelSize:17; font.weight:600
                    }
                    Column {
                        width:parent.width
                        Metric {width:parent.width; label:"标定时间"; value:win.d.stamp || "—"}
                        Metric {width:parent.width; label:"已检测角点"; value:win.d.saved ? "54 / 54":"—"}
                        Metric {width:parent.width; label:"均方根误差"; value:win.d.rms}
                        Metric {width:parent.width; label:"最大误差"; value:win.d.peak}
                    }
                    G.Type {
                        width:parent.width; text:win.d.board_message.text
                        color:win.d.board_message.fg; wrapMode:Text.Wrap; lineHeight:1.17
                    }
                }
                Action {
                    x:19; width:parent.width-38; height:44; control:"next_btn"
                    anchors.bottom:parent.bottom; anchors.bottomMargin:19; kind:"quiet"
                    text:"机械臂对点   →"
                }
            }
        }

        Item {
            anchors.fill:parent; visible:win.d.page===1
            G.Plate {
                frostedBackground:softPaper
                anchors {left:parent.left; top:parent.top; right:records.left; rightMargin:14;
                         bottom:status.top; bottomMargin:14}
                coating:"#bafbfdff"
                Item {
                    id:navigation
                    anchors {left:parent.left; right:parent.right; leftMargin:20; rightMargin:20}
                    height:61
                    G.Mark {anchors.verticalCenter:parent.verticalCenter; icon:"target"; width:22}
                    G.Type {x:31; height:parent.height; text:win.d.title.text; font.pixelSize:18; font.weight:630}
                    Row {
                        anchors.right:parent.right; anchors.verticalCenter:parent.verticalCenter; spacing:10
                        Action {control:"auto_points"; icon:"hand"; kind:"quiet"; height:36; visible:enabled}
                        Action {control:"undo"; icon:"refresh"; kind:"quiet"; height:36}
                        Action {control:"shot"; icon:"camera"; kind:"blue"; height:36}
                    }
                }
                G.Type {
                    id:instructions; anchors {left:navigation.left; right:navigation.right; top:navigation.bottom}
                    text:win.d.guide.text; color:"#425f7d"; wrapMode:Text.Wrap
                }
                Monitor {
                    channel:"pointImage"; crosshair:win.d.clickable
                    frosted:!win.d.clickable
                    anchors {left:parent.left; right:parent.right; leftMargin:12; rightMargin:12;
                             top:instructions.bottom; topMargin:12; bottom:position.top}
                }
                G.Type {
                    id:position; anchors {left:navigation.left; right:navigation.right; bottom:parent.bottom}
                    height:Math.max(54,implicitHeight+22); font.weight:540; wrapMode:Text.Wrap
                    text:win.d.xy.text
                }
            }
            G.Plate {
                frostedBackground:softPaper
                id:records; width:area.sideWidth
                anchors {top:parent.top; right:parent.right; bottom:status.top; bottomMargin:14}
                Item {
                    anchors.fill:parent; anchors.margins:21
                    Column {
                        id:rowHead
                        width:parent.width; spacing:12
                        Item {
                            width:parent.width; height:28
                            G.Type {height:parent.height; text:"三指中心对点"; font.pixelSize:19; font.weight:635}
                            G.Type {height:parent.height; anchors.right:parent.right; text:win.d.progress.text; color:"#006ade"; font.pixelSize:17; font.weight:600}
                        }
                        G.Type {
                            width:parent.width; color:"#465f7c"; wrapMode:Text.Wrap; lineHeight:1.18
                            text:"三指围成的中心对准标记，停稳后记录。手腕可转动，保持手指开合和中心高度一致。"
                        }
                        Item {
                            width:parent.width; height:24
                            G.Type {height:parent.height; text:"点位"; color:"#4e6787"; font.pixelSize:13}
                            G.Type {height:parent.height; anchors.right:parent.right; text:"工具点原始 X / Y  ·  mm"; color:"#4e6787"; font.pixelSize:13}
                        }
                    }
                    Item {
                        id:points
                        anchors {left:parent.left; right:parent.right; top:rowHead.bottom; bottom:pointMeta.top; topMargin:5; bottomMargin:14}
                        Repeater {
                            model:5
                            delegate:Item {
                                id:point; required property int index
                                property var reading:win.d["value"+index]
                                width:points.width; height:points.height/5; y:index*height
                                Rectangle {width:parent.width; height:1; color:"#2214355e"}
                                Action {
                                    anchors.verticalCenter:parent.verticalCenter
                                    control:"record"+point.index; kind:"quiet"; height:39; width:141
                                }
                                G.Type {
                                    anchors.right:parent.right; height:parent.height
                                    text:point.reading.text; color:point.reading.fg; font.weight:560
                                }
                                Item {
                                    anchors.fill:parent
                                    HoverHandler { onHoveredChanged:desk.highlight(hovered ? point.index : -1) }
                                }
                            }
                        }
                    }
                    Column {
                        id:pointMeta
                        anchors {left:parent.left; right:parent.right; bottom:parent.bottom}
                        spacing:7
                        Rectangle {width:parent.width; height:1; color:"#2214355e"}
                        Details {width:parent.width; details:win.d.meta.text}
                        G.Type {text:"三指中心高度差 ≤ "+win.d.zLimit+" mm    ·    允许不同朝向"; font.pixelSize:13; color:"#455c78"}
                    }
                }
            }
            G.Plate {
                frostedBackground:softPaper
                id:status; anchors {bottom:parent.bottom; left:parent.left; right:parent.right}
                height:Math.max(80,msg.height+24); coating:"#cafbfeff"
                G.Mark {x:19; anchors.verticalCenter:parent.verticalCenter; width:23; icon:"info"; ink:win.d.hint.fg}
                Column {
                    id:msg; spacing:4
                    anchors {left:parent.left; leftMargin:55; right:save.left; rightMargin:15; verticalCenter:parent.verticalCenter}
                    G.Type {width:parent.width; text:win.d.hint.text; color:win.d.hint.fg; wrapMode:Text.Wrap; font.weight:560}
                    G.Type {width:parent.width; text:win.d.detail.text; color:"#465e7b"; wrapMode:Text.Wrap; font.pixelSize:13}
                }
                Action {
                    id:save; anchors {right:parent.right; rightMargin:19; verticalCenter:parent.verticalCenter}
                    width:180; height:45; control:"solve_btn"; icon:"save"; kind:"blue"; size:16
                }
            }
        }
        Loader {
            anchors.fill:parent
            active:win.d.page===2
            sourceComponent:Component { Review {} }
        }
    }
}
