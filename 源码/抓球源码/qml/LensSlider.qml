import QtQuick
Item {
    id: slider
    required property var field
    enabled: field.enabled
    implicitHeight: 32
    activeFocusOnTab: enabled
    Accessible.role: Accessible.Slider
    Accessible.name: field.title+" "+field.text+" "+field.unit
    Accessible.onIncreaseAction: nudge(1)
    Accessible.onDecreaseAction: nudge(-1)
    readonly property real ratio: (field.value-field.low)/(field.high-field.low)
    readonly property real span: width-32
    readonly property real centerX: 16+ratio*span
    property real pressed: mouse.pressed && enabled ? 1 : 0
    property real hover: enabled && (mouse.pressed ? mouse.containsMouse : thumbHover.hovered) ? 1 : 0
    Behavior on pressed { SpringAnimation { spring: 6.4; damping: .34; epsilon: .001 } }
    Behavior on hover { NumberAnimation { duration: 110; easing.type: Easing.OutQuad } }
    function send(raw) {
        const steps = Math.round((raw-field.low)/field.step)
        const value = Math.min(field.high,Math.max(field.low,field.low+steps*field.step))
        const exact = Number(value.toFixed(field.step===1 ? 0 : 1))
        if(enabled && (exact!==field.value || field.error)) board.slide(field.key,exact)
    }
    function nudge(dir) { send(field.value+dir*field.step) }
    Keys.onLeftPressed: nudge(-1)
    Keys.onRightPressed: nudge(1)
    Keys.onPressed: e=> {
        if(e.key===Qt.Key_Home || e.key===Qt.Key_End) {
            send(e.key===Qt.Key_Home ? field.low : field.high)
            e.accepted=true
        }
    }
    Rectangle {
        anchors.fill: parent; radius: height/2
        visible: slider.activeFocus && !mouse.pressed
        color: "transparent"; border.width: 1; border.color: "#69006cff"
    }
    Item {
        id: track
        anchors.fill: parent
        Rectangle {
            x: 6; width: parent.width-12; height: 6+slider.pressed*1.5
            anchors.verticalCenter: parent.verticalCenter
            radius: height/2; color: "#afc0d6"
            Rectangle {
                height: parent.height; width: slider.centerX-6; radius: height/2
                color: slider.enabled ? "#007aff" : "#8ba2bf"
            }
        }
    }
    ShaderEffectSource {
        id: texture
        anchors.fill: parent; sourceItem:track; hideSource: true; live:true; smooth:true
    }
    Rectangle {
        x: lens.x-1; y: lens.y+2; width:lens.width+2; height:lens.height+1
        radius: height/2; color:"#19043362"
        Rectangle { anchors.fill:parent; anchors.margins:-1.5; radius:height/2;color:"#0e033752" }
    }
    Glass {
        id: lens
        // 圆钮在滑轨的鼠标区域上方接收悬停，按下和拖动仍由滑轨处理。
        z: 1
        HoverHandler { id: thumbHover }
        source:texture
        x: slider.centerX-width/2
        y: (slider.height-height)/2
        width: 32+slider.pressed*4+slider.hover*1.8
        height: 20+slider.pressed*2.5+slider.hover*1.2
        radius:height/2
        coating: slider.enabled ? Qt.rgba(1,1,1,Math.min(1,.966-.85*slider.pressed)) : "#f0e1e8f0"
        contact: Qt.point((mouse.mouseX-x)/width,(mouse.mouseY-y)/height)
        power: .64+slider.pressed*.82; push: slider.pressed; over:slider.hover
        frost: 1.5; glow: .66
    }
    MouseArea {
        id:mouse
        anchors.fill:parent
        hoverEnabled:true; cursorShape:Qt.PointingHandCursor
        preventStealing:true
        property real delta
        function move(px) {
            slider.send(field.low+(px-delta-16)/slider.span*(field.high-field.low))
        }
        onPressed: e => {
            slider.forceActiveFocus(Qt.MouseFocusReason)
            delta = Math.abs(e.x-slider.centerX)<16 ? e.x-slider.centerX : 0
            if(delta===0) move(e.x)
        }
        onPositionChanged: e=> { if(pressed) move(e.x) }
    }
}
