import QtQuick
import QtQuick.Effects
import QtQuick.Window
import Picker 1.0

Window {
    id: win
    title: "智能抓球"
    width:Math.min(1460,Math.round(Screen.desktopAvailableWidth*.96))
    height:Math.min(918,Math.round(Screen.desktopAvailableHeight*.94))
    minimumWidth:Math.min(1050,Math.round(Screen.desktopAvailableWidth*.92))
    minimumHeight:Math.min(704,Math.round(Screen.desktopAvailableHeight*.88))
    // 入口设置好窗口图标后再显示，避免任务栏先取到默认图标。
    visible:false
    color:"#dfeeff"
    onClosing: e=> {e.accepted=false;board.requestClose()}
    Item {
        id:stage
        property var info:board.display
        property real zoom: Math.min(1,win.width/1200,win.height/865)
        width:win.width/zoom; height:win.height/zoom
        scale:zoom; transformOrigin:Item.TopLeft
        Rectangle {
            id:sky; anchors.fill:parent
            gradient:Gradient {
                GradientStop {position:0; color:"#132c51"}
                GradientStop {position:.46; color:"#316694"}
                GradientStop {position:1; color:"#102442"}
            }
            Rectangle {
                anchors.fill:parent
                gradient:Gradient {
                    orientation:Gradient.Horizontal
                    GradientStop {position:0; color:"#3810294a"}
                    GradientStop {position:.36; color:"#245ad5e7"}
                    GradientStop {position:1; color:"#681d2157"}
                }
            }
        }
        ShaderEffectSource {
            id:paper;anchors.fill:parent; sourceItem:sky; hideSource:true; live:true; smooth:true
        }
        // 面板共用一次模糊后的壁纸，不再叠加错位的山脊轮廓。
        MultiEffect {
            id:softPaper
            anchors.fill:parent; visible:false
            source:paper; autoPaddingEnabled:false
            blurEnabled:true; blurMax:32; blur:1
            layer.enabled:true; layer.smooth:true
        }
        Rectangle {
            width:parent.width;height:110
            gradient:Gradient {
                GradientStop {position:0; color:"#860d1d39"}
                GradientStop {position:1; color:"#000d1d39"}
            }
        }
        MouseArea { anchors.fill:parent; onPressed:stage.forceActiveFocus() }
        Item {
            id:header
            x:24; width:parent.width-2*x; height:48; y:15
            Type {
                anchors { left:parent.left; right:tools.left; rightMargin:15; verticalCenter:parent.verticalCenter }
                font.pixelSize:14; font.weight:520; lineHeight:1.18
                color:stage.info.meta.fg==="#885008" ? "#ffe2a5" : stage.info.meta.fg==="#d72b37" ? "#ffc5c0" : "#edf6ff"
                text:stage.info.meta.text; wrapMode:Text.Wrap
            }
            Row {
                id:tools
                spacing:9;anchors.right:parent.right;anchors.verticalCenter:parent.verticalCenter
                Repeater {
                    model:[["logs_btn","运行日志","logs"],["edit_offsets","更多设置","tune"],["calibrate","联合标定","target"],["reload","重新读取","refresh"]]
                    delegate:Pill {
                        required property var modelData
                        readonly property var value:stage.info[modelData[0]]
                        objectName:modelData[0]
                        text: modelData[0]==="logs_btn" && value.text.includes("未保存") ? "日志未保存" : modelData[1]
                        kind:"toolbar"
                        ink: text==="日志未保存" ? "#ffb9b2" : enabled ? "#ffffff":"#bfd0e2"
                        icon:modelData[2];enabled:value.enabled;height:40
                        onClicked:board.action(modelData[0])
                    }
                }
            }
        }
        Item {
            id:workspace
            anchors { left:parent.left;right:parent.right;top:header.bottom;bottom:footer.top;
                      leftMargin:18;rightMargin:18;topMargin:14;bottomMargin:14 }
            Side {
                id:side
                frostedBackground:softPaper
                anchors {top:parent.top;bottom:parent.bottom;right:parent.right}
                width:Math.min(440,Math.max(414,workspace.width*.303))
            }
            Item {
                anchors { left:parent.left;right:side.left;rightMargin:14;top:parent.top;bottom:parent.bottom }
                Plate {
                    id:panel
                    frostedBackground:softPaper
                    anchors {left:parent.left;right:parent.right;top:parent.top;bottom:balls.top;bottomMargin:14}
                    coating:"#bafbfdff"
                    Item {
                        id:legend
                        anchors {top:parent.top;left:parent.left;right:parent.right;leftMargin:21;rightMargin:21}
                        height:51
                        Mark {icon:"camera"; anchors.verticalCenter:parent.verticalCenter; width:21;ink:"#152e4a"}
                        Type {height:parent.height;x:29;text:"实时识别";font.pixelSize:18;font.weight:620}
                        Type {anchors.right:parent.right;height:parent.height;text:stage.info.cam.text;color:stage.info.cam.fg;font.pixelSize:13;font.weight:535}
                    }
                    Item {
                        id:monitor; objectName:"monitor"
                        anchors { top:legend.bottom;bottom:hints.top;bottomMargin:11;left:parent.left;right:parent.right;leftMargin:12;rightMargin:12 }
                        Glass {
                            visible:stage.info.cameraOn
                            anchors.fill:parent; radius:18
                            coating:"#ad08182f"; frost:13; power:.24; glow:.08
                        }
                        CameraFeed { objectName:"camera"; anchors.fill:parent }
                        Row {
                            objectName:"cameraPlaceholder"
                            visible:!stage.info.cameraOn
                            anchors.centerIn:parent; spacing:11
                            Mark {icon:"camera";width:23;ink:"white";anchors.verticalCenter:parent.verticalCenter}
                            Type {text:stage.info.cam.text; font.pixelSize:16; color:"white"}
                        }
                    }
                    Column {
                        id:hints;spacing:4
                        anchors {left:legend.left;right:legend.right;bottom:parent.bottom;bottomMargin:15}
                        Type {text:stage.info.route.text;visible:text.length>0;width:parent.width;wrapMode:Text.Wrap;font.pixelSize:14;font.weight:550}
                        Type {text:stage.info.tip.text;width:parent.width;wrapMode:Text.Wrap;color:stage.info.tip.fg;font.pixelSize:13}
                    }
                }
                Row {
                    id:balls
                    anchors { bottom:parent.bottom;left:parent.left;right:parent.right }
                    // 三张卡共用一行，只有展开第一张或合上最后一张时才调整预览高度。
                    height:173 + (openCount > 0 ? 80 : 0)
                    property int openCount:0
                    Behavior on height { NumberAnimation {duration:200; easing.type:Easing.OutCubic} }
                    spacing:12
                    Repeater {
                        model:3
                        delegate:BallCard {
                            required property int index
                            frostedBackground:softPaper
                            height:balls.height;width:(balls.width-2*balls.spacing)/3
                            ball:stage.info.balls[index]
                            onExpandedChanged:balls.openCount += expanded ? 1 : -1
                        }
                    }
                }
            }
        }
        Plate {
            id:footer
            frostedBackground:softPaper
            x:18;width:parent.width-2*x
            height:Math.max(72,status.height+21)
            anchors.bottom:parent.bottom;anchors.bottomMargin:15
            coating:"#bdfbfeff"
            Mark {
                anchors.verticalCenter:parent.verticalCenter;x:20; icon:"info"; width:24
                ink:stage.info.state.fg
            }
            Column {
                id:status;spacing:4
                anchors {verticalCenter:parent.verticalCenter;left:parent.left;leftMargin:56;right:stop.left;rightMargin:18}
                Type {objectName:"statusText";text:stage.info.state.text;color:stage.info.state.fg;font.weight:585;font.pixelSize:15;width:parent.width;wrapMode:Text.Wrap}
                Type {text:"手动停止后不会自动松手或回位。遇险请按现场急停。";font.pixelSize:13;color:"#495e77"}
            }
            Pill {
                id:stop; objectName:"cancel_btn"
                width:176; height:46; text:"停止动作"; size:15; kind:"danger"
                anchors {right:parent.right; rightMargin:15;verticalCenter:parent.verticalCenter}
                enabled:stage.info.cancel_btn.enabled
                onClicked:board.action("cancel_btn")
            }
        }
        Loader {
            anchors.fill:parent
            active:!!board.editor.active; source:"OffsetSheet.qml"
        }
    }
}
