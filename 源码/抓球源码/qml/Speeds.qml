import QtQuick
Item {
    id: settings
    property var cfg: board.tuning
    Rectangle {
        id: segment
        width: 173; height: 35; radius: 18; color: "#1a244672"
        anchors.top: parent.top
        Rectangle {
            x: cfg.accel ? 88 : 3; width:82; height:29; y:4; radius:15; color:"#210a2240"
            Behavior on x { SpringAnimation {spring:4.5; damping:.36; epsilon:.01} }
        }
        Glass {
            x: cfg.accel ? 88 : 3; width:82; height:29; y:3; radius:15; coating:"#f4ffffff"; frost:4
            Behavior on x { SpringAnimation {spring:4.5; damping:.36; epsilon:.01} }
        }
        Repeater {
            model:2
            delegate: Item {
                required property int index
                x:index*85+2; width:85; height:parent.height
                objectName:"mode"+index
                Type {
                    anchors.centerIn:parent
                    text:index ? "加速度" : "速度"
                    font.pixelSize:14; font.weight:(!!index===cfg.accel) ? 610 : 470
                    color:(!!index===cfg.accel) ? "#14243a" : "#516076"
                }
                MouseArea {
                    anchors.fill:parent; cursorShape:Qt.PointingHandCursor
                    enabled:cfg.toggle.enabled
                    onClicked:{settings.forceActiveFocus();board.switchGroup(!!index)}
                }
            }
        }
    }
    Pill {
        objectName:"save"
        height:35; width:124; anchors.right:parent.right
        icon:"save"; size:13; kind:"quiet"
        enabled:cfg.save.enabled; text:cfg.save.text
        onClicked:board.action("save")
    }
    Item {
        id: sliders
        anchors { top:segment.bottom; topMargin:6; left:parent.left; right:parent.right; bottom:note.top; bottomMargin:note.visible ? 2 : 0 }
        Repeater {
            model: 7
            delegate: Item {
                id: line
                required property int index
                property var f: cfg.rows[index]
                width: sliders.width; height: sliders.height/7; y:index*height
                Type {
                    anchors.verticalCenter:parent.verticalCenter
                    text:f.title; font.weight: 520
                    font.pixelSize:14
                }
                Type {
                    x:63; anchors.verticalCenter:parent.verticalCenter
                    text: index===6 && cfg.accel ? "仅速度" : f.span
                    font.pixelSize:11; color:"#566a85"
                }
                LensSlider {
                    objectName:"slider"+line.index
                    anchors { verticalCenter:parent.verticalCenter; left:parent.left; leftMargin:110; right:valueBox.left; rightMargin:9 }
                    field:line.f; height:Math.min(34,line.height)
                }
                Rectangle {
                    id:valueBox
                    width:52; height: Math.min(29,line.height-2)
                    anchors {right:unit.left; rightMargin:6; verticalCenter:parent.verticalCenter}
                    color: f.error ? "#ffe4e3" : f.enabled ? "#cffffffF" : "#68ffffff"
                    radius:9; border.width:input.activeFocus || f.error ? 1.5 : .7
                    border.color:f.error ? "#f04339" : input.activeFocus ? "#077cf8" : "#24234876"
                    TextInput {
                        id:input
                        objectName:"input"+line.index
                        anchors.fill:parent; text:f.text; selectByMouse:true
                        enabled:f.enabled; activeFocusOnTab:enabled
                        verticalAlignment: TextInput.AlignVCenter; horizontalAlignment:TextInput.AlignHCenter
                        font.pixelSize:14; font.weight:545; color: f.error ? "#bf2037" : enabled ? "#0463c9" : "#607286"
                        inputMethodHints: Qt.ImhFormattedNumbersOnly
                        clip:true
                        onTextEdited: board.edit(line.f.key,text)
                        onEditingFinished: board.formatValue(line.f.key)
                    }
                }
                Type {
                    id:unit
                    width:43; anchors.right:parent.right
                    anchors.verticalCenter:parent.verticalCenter
                    font.pixelSize:12; text:line.f.unit; color:"#536983"
                }
            }
        }
    }
    Type {
        id:note
        anchors.bottom: parent.bottom
        visible: text.length > 0
        height: visible ? implicitHeight : 0
        width:parent.width; font.pixelSize:12
        color:cfg.status.fg; text:cfg.status.text
    }
}
