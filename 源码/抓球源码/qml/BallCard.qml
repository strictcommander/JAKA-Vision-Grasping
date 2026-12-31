import QtQuick
Plate {
    id: card
    required property var ball
    readonly property bool compact: width<277
    readonly property real gutter: compact ? 13 : 18
    property bool expanded:false
    readonly property var offset:ball.offset
    readonly property string summary: {
        if (!expanded || !offset) return ""
        const values = offset.right
        const n = offset.cell ? values[offset.cell-1] : values[0]
        const x = offset.cell || values.every(v => v === n) ? horizontal(n) : "按格"
        const z = offset.down === 0 ? "高度 0" : (offset.down > 0 ? "下 " : "上 ") + Math.abs(offset.down)
        return x + "  ·  " + z + " mm"
    }
    function horizontal(n) {
        return n === 0 ? "水平 0" : (n > 0 ? "右 " : "左 ") + Math.abs(n)
    }
    onOffsetChanged:if (!offset) expanded=false
    radius:24
    coating:"#b6fbfdff"
    Image {
        id:orb
        source:card.ball.key+".svg"; sourceSize:Qt.size(148,148)
        x:card.gutter-3; y:10; width:38; height:38; mipmap:true
    }
    Type {
        id: title; text:card.ball.name
        anchors {left:orb.right;leftMargin:6;verticalCenter:orb.verticalCenter}
        font.pixelSize:18; font.weight:640
    }
    Type {
        text:card.ball.diameter+" mm"; font.pixelSize:12
        color:"#576d88"
        anchors {left:title.right;leftMargin:8;verticalCenter:orb.verticalCenter}
    }
    Type {
        text:card.ball.location.text; color:card.ball.location.fg
        font.pixelSize:13; font.weight:540
        anchors { right:parent.right;rightMargin:card.gutter;verticalCenter:orb.verticalCenter }
    }
    Item {
        id:offsets
        x:card.gutter-4; width:card.width-2*x
        anchors.verticalCenter:parent.verticalCenter
        anchors.verticalCenterOffset:-17
        height:34+reveal
        property real reveal:card.expanded ? 80 : 0
        Behavior on reveal { NumberAnimation {duration:200; easing.type:Easing.OutCubic} }
        Rectangle {
            id:toggle
            objectName:"offsetToggle_"+card.ball.key
            width:parent.width; height:34; radius:12
            color:tap.pressed ? "#afffffff" : hover.hovered ? "#90ffffff" : "#57ffffff"
            enabled:!!card.offset
            activeFocusOnTab:true
            border.width:activeFocus ? 1 : 0; border.color:"#007aff"
            Accessible.role:Accessible.Button
            Accessible.name:card.ball.name+"其他信息 "+card.summary
            Accessible.description:card.expanded ? "收起" : "展开"
            Accessible.onPressAction:card.expanded=!card.expanded
            Keys.onSpacePressed:card.expanded=!card.expanded
            Keys.onReturnPressed:card.expanded=!card.expanded
            HoverHandler { id:hover; cursorShape:Qt.PointingHandCursor }
            TapHandler { id:tap; onTapped:card.expanded=!card.expanded }
            Type {
                id:label; x:10; height:parent.height
                text:"其他信息"; font.weight:560; font.pixelSize:13
            }
            Type {
                anchors { left:label.right; leftMargin:6; right:arrow.left; rightMargin:5 }
                height:parent.height; horizontalAlignment:Text.AlignRight
                font.pixelSize:13; fontSizeMode:Text.HorizontalFit; minimumPixelSize:10
                text:card.summary; color:"#234f7d"
            }
            Mark {
                id:arrow; icon:"chevron"; width:16; ink:"#285c91"
                anchors {right:parent.right; rightMargin:8; verticalCenter:parent.verticalCenter}
                visible:!!card.offset; rotation:180*offsets.reveal/80
            }
        }
        Item {
            anchors.top:toggle.bottom; width:parent.width; height:offsets.reveal
            clip:true; visible:height>0
            Grid {
                objectName:"offsetGrid_"+card.ball.key
                y:5; columns:3; spacing:3; width:parent.width
                Repeater {
                    model:card.offset ? 9 : 0
                    delegate:Rectangle {
                        required property int index
                        readonly property bool current:card.offset && card.offset.cell===index+1
                        width:(offsets.width-6)/3; height:23; radius:7
                        color:current ? "#0075ea" : "#6effffff"
                        Type {
                            x:6; height:parent.height; text:index+1
                            color:current ? "#def4ff" : "#527294"; font.pixelSize:11
                        }
                        Type {
                            anchors {right:parent.right; rightMargin:6}
                            height:parent.height; font.weight:560; font.pixelSize:12
                            color:current ? "white" : "#183e65"
                            text:card.offset ? card.horizontal(card.offset.right[index]) : ""
                        }
                    }
                }
            }
        }
    }
    Type {
        x:card.gutter; y:card.height-79; width:card.width-2*x
        font.pixelSize:13; font.weight:560
        text:card.ball.status.text; color:card.ball.status.fg
    }
    Pill {
        anchors {bottom:parent.bottom;bottomMargin:13;left:parent.left;right:parent.right;margins:13}
        height:38; kind:"quiet"; text:"单抓"+card.ball.name+"（不避让其他球）"
        icon:"hand"; enabled:card.ball.enabled; objectName:card.ball.key
        onClicked:board.action(card.ball.key)
    }
}
