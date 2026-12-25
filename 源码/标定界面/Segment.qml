import QtQuick
import "../抓球源码/qml" as G

Rectangle {
    id: group
    required property var options
    required property int selected
    property bool steps: false
    property real gap: 4
    component StepGlass: G.Glass {
        fragmentShader: Qt.resolvedUrl("../抓球源码/qml/glass.frag.qsb")
        radius: height/2
        frost: 5
    }
    readonly property real part: (width-2*gap)/options.length
    height: 42; radius: height/2
    color: steps ? "transparent" : "#19244574"
    border.color: steps ? "transparent" : "#17ffffff"
    HoverHandler { id: pointer; enabled: group.steps }
    StepGlass {
        source: paper
        visible: group.steps
        anchors.fill: parent
        coating: "#65203858"; glow: .78; power: 1.2
        contact: pointer.hovered ? Qt.point(pointer.point.position.x/width, pointer.point.position.y/height)
                                 : Qt.point(.30,.30)
        over: pointer.hovered ? 1 : 0
        Behavior on over { NumberAnimation { duration:110; easing.type:Easing.OutQuad } }
    }
    Item {
        id: indicator
        objectName: "selectionLens"
        property real position: Math.max(0, group.selected)
        visible: group.selected >= 0
        width: group.part; height: parent.height-2*group.gap
        x: group.gap+position*group.part; y: group.gap
        Behavior on position {
            NumberAnimation { duration:group.steps ? 265 : 220; easing.type:Easing.OutQuad }
        }
        Rectangle {
            visible: !group.steps
            anchors.fill:parent; color:"#faffffff"; radius:height/2
        }
        StepGlass {
            source: paper
            visible: group.steps
            anchors.fill: parent
            coating: "#c5e6f5ff"; frost: 6; power: 1.45; glow: .93
            contact: pointer.hovered ? Qt.point(Math.max(0, Math.min(1, (pointer.point.position.x-indicator.x)/width)),
                                                pointer.point.position.y/group.height) : Qt.point(.3,.3)
        }
    }
    Repeater {
        model: group.options
        delegate: Item {
            id: tab
            required property int index
            required property string modelData
            readonly property var info: desk.ui[modelData]
            property real highlight: (hit.containsMouse || activeFocus) && index!==group.selected ? 1 : 0
            Behavior on highlight { NumberAnimation {duration:110; easing.type:Easing.OutQuad} }
            // 字色跟随滑动中的玻璃，连续切页时也能看清当前文字。
            readonly property bool lit: group.steps ? Math.abs(index-indicator.position)<.5 : index===group.selected
            readonly property color ink: lit ? (group.steps ? "#004daa" : "#0074ea")
                                               : group.steps ? (enabled ? "#ffffff" : "#a1bddb")
                                                             : (enabled ? "#203d60" : "#74869a")
            objectName: modelData
            width: group.part; height: parent.height
            x: group.gap+index*group.part
            enabled: info.enabled; activeFocusOnTab: enabled
            Accessible.role: Accessible.PageTab
            Accessible.name: (group.steps ? (index+1)+" " : "")+info.text
            Accessible.selected: index===group.selected
            Accessible.onPressAction: if (enabled) desk.action(modelData)
            Keys.onPressed: e => {
                if ([Qt.Key_Space, Qt.Key_Return, Qt.Key_Enter].includes(e.key)) {
                    if (!e.isAutoRepeat) desk.action(modelData)
                    e.accepted = true
                }
            }
            Rectangle {
                anchors.fill:parent; anchors.topMargin:4; anchors.bottomMargin:4
                visible: !group.steps
                radius:height/2; color:"#5dffffff"; opacity:tab.highlight
            }
            StepGlass {
                source: paper
                anchors.fill:parent; anchors.topMargin:group.gap; anchors.bottomMargin:group.gap
                coating:"#56254c77"; glow:.8; over:tab.highlight
                visible: group.steps && opacity>0
                contact:Qt.point(hit.mouseX/tab.width, hit.mouseY/tab.height)
                push: hit.pressed && hit.containsMouse ? 1 : 0
                opacity: Math.max(tab.highlight*.57, push*.82)
                Behavior on push { NumberAnimation {duration:105; easing.type:Easing.OutQuad} }
            }
            Row {
                anchors.centerIn:parent
                spacing:7
                Rectangle {
                    visible:group.steps
                    width:19; height:19; radius:width/2
                    anchors.verticalCenter:parent.verticalCenter
                    color:tab.lit ? "#0873e8" : "#17ffffff"
                    border.color:tab.lit ? "transparent" : "#aaffffff"
                    G.Type {
                        anchors.centerIn:parent
                        text:tab.index+1; font.pixelSize:12; font.weight:640; color:"white"
                    }
                }
                G.Type {
                    anchors.verticalCenter:parent.verticalCenter
                    text:tab.info.text; color:tab.ink
                    font.pixelSize:14; font.weight:tab.index===group.selected ? 640 : 520
                }
            }
            MouseArea {
                id:hit; anchors.fill:parent
                hoverEnabled:true; cursorShape:Qt.PointingHandCursor
                onClicked:desk.action(tab.modelData)
            }
        }
    }
}
