import QtQuick
import "../抓球源码/qml" as G

Item {
    id:page
    readonly property var r:desk.ui.review
    readonly property color green:"#00775d"
    readonly property color amber:"#984a00"
    readonly property color ink:"#162d48"
    readonly property color dim:"#465f7b"
    Loader {
        anchors.fill:parent
        sourceComponent:page.r.ready ? results : pending
    }
    Component {
        id:pending
        G.Plate {
            frostedBackground:softPaper
            Column {
                width:Math.min(760,parent.width-60); anchors.centerIn:parent; spacing:18
                G.Mark {anchors.horizontalCenter:parent.horizontalCenter; icon:"target"; width:49; ink:"#0a75ed"}
                G.Type {anchors.horizontalCenter:parent.horizontalCenter; text:page.r.title; font.pixelSize:24; font.weight:640}
                G.Type {width:parent.width; horizontalAlignment:Text.AlignHCenter; text:page.r.text; wrapMode:Text.Wrap; color:page.dim}
                Action {anchors.horizontalCenter:parent.horizontalCenter; control:"tab1"; text:"去记录点位"; kind:"blue"; width:170; height:43}
            }
        }
    }
    Component {
        id:results
        Item {
            Row {
                id:metrics; spacing:12
                width:parent.width; height:126
                Repeater {
                    model:page.r.metrics
                    delegate:G.Plate {
                        frostedBackground:softPaper
                        id:card
                        required property var modelData
                        required property int index
                        width:(metrics.width-36)/4; height:metrics.height; radius:24
                        coating:index===3 ? "#eef0f8ff":"#d3fbfdff"
                        G.Type {
                            x:22; y:19; text:card.modelData.name
                            color:page.dim; font.weight:525; font.pixelSize:15
                        }
                        Row {
                            x:21; y:49; spacing:8
                            G.Type {
                                id:number; text:card.modelData.value; font.pixelSize:34; font.weight:625
                                color:card.modelData.over ? page.amber : card.index===3 ? "#006bdf":page.ink
                            }
                            G.Type {anchors.baseline:number.baseline; text:"mm"; font.pixelSize:16; color:page.dim}
                        }
                    }
                }
            }
            G.Plate {
                frostedBackground:softPaper
                id:summary
                anchors {left:parent.left; right:parent.right; bottom:parent.bottom}
                height:91; coating:"#d2fbfeff"
                G.Mark {
                    x:21; anchors.verticalCenter:parent.verticalCenter
                    icon:page.r.warning ? "info":"check"; width:26; ink:page.r.warning ? page.amber:page.green
                }
                Column {
                    x:59; anchors.verticalCenter:parent.verticalCenter; spacing:7
                    G.Type {text:page.r.verdict; font.weight:620; font.pixelSize:16; color:page.r.warning ? page.amber:page.green}
                    G.Type {text:page.r.scope; font.pixelSize:13; color:page.dim}
                }
                Column {
                    anchors {right:parent.right; rightMargin:22; verticalCenter:parent.verticalCenter}
                    spacing:6
                    G.Type {
                        anchors.right:parent.right; text:page.r.title
                        color:page.r.confirmed ? page.amber:page.green; font.weight:605
                    }
                    G.Type {text:page.r.saved; color:page.dim; font.pixelSize:13}
                }
            }
            G.Plate {
                frostedBackground:softPaper
                id:verify
                anchors {right:parent.right; top:metrics.bottom; bottom:summary.top; topMargin:14; bottomMargin:14}
                width:Math.max(370,parent.width*.305)
                Item {
                    anchors.fill:parent; anchors.margins:23
                    G.Type {id:title; text:"右下点独立验证"; font.pixelSize:19; font.weight:635}
                    G.Type {
                        id:details; width:parent.width
                        anchors.top:title.bottom; anchors.topMargin:11
                        text:"右下点不参与拟合。以下为换算到中心点手腕姿态的末端坐标，单位为毫米。"
                        color:page.dim; font.pixelSize:14; wrapMode:Text.Wrap; lineHeight:1.17
                    }
                    Column {
                        anchors {top:details.bottom; topMargin:18; left:parent.left; right:parent.right; bottom:limit.top; bottomMargin:17}
                        Repeater {
                            model:page.r.coords
                            delegate:Metric {
                                required property var modelData
                                required property int index
                                height:parent.height/3; width:parent.width
                                label:modelData.name; value:modelData.text
                                ink:index===2 && page.r.metrics[3].over ? page.amber:page.ink
                                Rectangle {width:parent.width; height:1; color:"#25183964"}
                            }
                        }
                    }
                    Column {
                        id:limit
                        width:parent.width; anchors.bottom:parent.bottom; spacing:12
                        Rectangle {width:parent.width; height:1; color:"#25183964"}
                        Metric {width:parent.width; label:"验收上限"; value:page.r.limit+" mm"}
                        Rectangle {
                            width:parent.width; height:10; radius:5; color:"#22062952"
                            Rectangle {
                                height:parent.height; radius:5; color:page.r.metrics[3].over ? "#e68c2b":"#007aff"
                                width:parent.width*Math.min(1,Number(page.r.metrics[3].value)/Number(page.r.limit))
                            }
                        }
                        Details {width:parent.width; details:page.r.reference}
                    }
                }
            }
            G.Plate {
                frostedBackground:softPaper
                anchors {left:parent.left; right:verify.left; rightMargin:14; top:verify.top; bottom:verify.bottom}
                Item {
                    anchors.fill:parent; anchors.margins:23
                    G.Type {id:caption; text:"五点留出复核"; font.pixelSize:19; font.weight:635}
                    G.Type {
                        id:description; width:parent.width
                        anchors.top:caption.bottom; anchors.topMargin:11; wrapMode:Text.Wrap
                        text:"用其余四点预测留出点。右下点用于独立验证，其他四点的留出误差仅供参考。"
                        color:page.dim
                    }
                    Row {
                        id:labels
                        anchors.top:description.bottom; anchors.topMargin:19
                        width:parent.width; height:38
                        Repeater {
                            model:["点位","桌面 X / Y  (mm)","本次偏差 (mm)","留出误差 (mm)"]
                            delegate:G.Type {
                                required property string modelData
                                required property int index
                                width:labels.width*[.21,.32,.23,.24][index]; height:labels.height
                                text:modelData; font.pixelSize:13; font.weight:520; color:page.dim
                                leftPadding:14
                            }
                        }
                    }
                    Item {
                        id:rows
                        anchors {left:parent.left; right:parent.right; top:labels.bottom; bottom:parent.bottom}
                        Repeater {
                            model:page.r.rows
                            delegate:Rectangle {
                                id:line
                                required property var modelData
                                required property int index
                                width:rows.width; height:rows.height/5; y:index*height
                                radius:14; color:index===4 ? "#b8e4f2ff":"transparent"
                                Rectangle {width:parent.width; height:1; color:"#22153757"; visible:line.index!==4}
                                Row {
                                    anchors.fill:parent
                                    Repeater {
                                        model:[line.modelData.name+(line.index===4 ? " · 验证":""),line.modelData.xy,
                                               line.modelData.error,line.modelData.held]
                                        delegate:G.Type {
                                            required property string modelData
                                            required property int index
                                            width:line.width*[.21,.32,.23,.24][index]; height:line.height
                                            text:modelData; leftPadding:14; font.pixelSize:15
                                            font.weight:index===0 || index===3 ? 610:490
                                            color:(index===2 && line.modelData.high || index===3 && line.modelData.warning) ?
                                                    page.amber : line.index===4 ? "#0068c9":page.ink
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
