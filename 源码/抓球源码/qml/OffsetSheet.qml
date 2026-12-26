import QtQuick

FocusScope {
    id: sheet
    focus: true
    readonly property var draft: board.editor
    readonly property var balls: ["baseball", "tennis", "pingpong"]
    readonly property int selected: balls.indexOf(draft.key)
    readonly property bool invalid: !!draft.error
    property real opening: 0

    Component.onCompleted: {
        focusTarget.forceActiveFocus(Qt.PopupFocusReason)
        opening = 1
    }
    Behavior on opening { NumberAnimation { duration: 200; easing.type: Easing.OutCubic } }

    // 让键盘焦点留在对话框内，Esc 由主窗口的事件过滤器处理。
    Keys.onPressed: function(event) {
        if (event.key === Qt.Key_Tab || event.key === Qt.Key_Backtab) {
            const items = [cameraField.input, tabs]
            for (let i = 0; i < cells.count; ++i)
                items.push(cells.itemAt(i).input)
            items.push(heightField.input, leadField.input, reset, cancel)
            if (save.enabled)
                items.push(save)
            const backwards = event.key === Qt.Key_Backtab || !!(event.modifiers & Qt.ShiftModifier)
            const current = items.findIndex(item => item.activeFocus)
            const next = current < 0 ? (backwards ? items.length-1 : 0)
                                     : (current + (backwards ? -1 : 1) + items.length) % items.length
            items[next].forceActiveFocus(backwards ? Qt.BacktabFocusReason : Qt.TabFocusReason)
        } else if (!event.isAutoRepeat && [Qt.Key_Return, Qt.Key_Enter, Qt.Key_Space].includes(event.key)) {
            for (const button of [reset, cancel, save]) {
                if (button.activeFocus && button.enabled) {
                    button.clicked()
                    break
                }
            }
        }
        event.accepted = true
    }
    Keys.onReleased: function(event) { event.accepted = true }

    Item { id: focusTarget }
    ShaderEffectSource {
        id: below
        sourceItem: workspace
        x: workspace.x; y: workspace.y; width: workspace.width; height: workspace.height
        textureSize: Qt.size(Math.round(width/8),Math.round(height/8))
        smooth: true; visible: false
    }
    Rectangle { anchors.fill: parent; color: "#55202c43"; opacity: sheet.opening }
    MouseArea {
        anchors.fill: parent
        acceptedButtons: Qt.AllButtons
        hoverEnabled: true
        preventStealing: true
        onPressed: focusTarget.forceActiveFocus(Qt.MouseFocusReason)
        onWheel: function(wheel) { wheel.accepted = true }
    }

    component OffsetField: Rectangle {
        id: field
        required property int fieldIndex
        property alias input: entry
        readonly property bool camera: fieldIndex === -1
        readonly property bool lead: fieldIndex === 10
        readonly property bool numbered: fieldIndex >= 0 && fieldIndex < 9
        radius: 14
        color: entry.activeFocus ? "#ffffff" : "#eef2f8"
        border.width: entry.activeFocus ? 2 : 1
        border.color: entry.activeFocus ? "#007aff" : "#dfe6f0"
        Behavior on border.color { ColorAnimation { duration: 110 } }
        Type {
            visible: field.numbered
            x: 14
            height: parent.height
            color: "#55708d"
            font.pixelSize: 13
            font.weight: 600
            text: field.fieldIndex + 1
        }
        MouseArea {
            anchors.fill: parent
            cursorShape: Qt.IBeamCursor
            onClicked: entry.forceActiveFocus(Qt.MouseFocusReason)
        }
        TextInput {
            id: entry
            objectName: field.camera ? "cameraHeight" : field.lead ? "closeMaxLead" : "offset" + field.fieldIndex
            anchors.fill: parent
            anchors.leftMargin: field.numbered ? 30 : 8
            anchors.rightMargin: 8
            horizontalAlignment: TextInput.AlignHCenter
            verticalAlignment: TextInput.AlignVCenter
            font.pixelSize: 18
            font.weight: 550
            font.hintingPreference: Font.PreferNoHinting
            color: "#182537"
            selectionColor: "#badcff"
            selectedTextColor: "#102645"
            clip: true
            selectByMouse: true
            inputMethodHints: Qt.ImhFormattedNumbersOnly
            Accessible.name: field.camera ? "摄像头高度，毫米" : field.lead ? "手指跟随偏差，度" : field.numbered
                ? "第 " + (field.fieldIndex+1) + " 格水平右移量，毫米" : "高度下调，毫米"
            // 完整保留编辑中的空串、负号和小数，由原有偏移校验决定是否可保存。
            text: !board.editor.active ? "" : field.camera ? board.editor.cameraHeight
                : field.lead ? board.editor.closeMaxLead : board.editor.fields[field.fieldIndex]
            onTextEdited: {
                if (field.camera) board.cameraHeight(text)
                else if (field.lead) board.closeMaxLead(text)
                else board.offset(field.fieldIndex, text)
            }
            onActiveFocusChanged: if (activeFocus) selectAll()
            onAccepted: focusTarget.forceActiveFocus()
        }
    }

    Item {
        anchors.centerIn: parent
        width: 530
        height: 674
        scale: Math.min(1, (sheet.width-28)/width, (sheet.height-28)/height) * (.965 + .035*sheet.opening)
        opacity: sheet.opening

        Rectangle { width: parent.width; height: parent.height; y: 6; radius: 30; color: "#1b071d38" }
        Glass {
            anchors.fill: parent
            radius: 30
            source: below
            coating: "#e8f9fbff"
            power: 1.58; frost: 24
        }
        Item {
            x: 26
            width: parent.width - 52
            height: parent.height
            Type { y: 20; height: 34; text: "更多设置（偏移量设置）"; font.pixelSize: 24; font.weight: 650 }
            Type { y: 24; height: 30; anchors.right: parent.right; text: "长度单位  mm"; color: "#5f7087" }
            Type { y: 64; height: 42; text: "摄像头高度"; font.pixelSize: 17; font.weight: 610 }
            Type { x: 99; y: 64; height: 42; text: "光心到台面"; color: "#52657c" }
            OffsetField {
                id: cameraField
                anchors.right: parent.right
                y: 64; width: (parent.width-16)/3; height: 42; fieldIndex: -1
            }
            Rectangle {
                id: tabs
                y: 122
                width: parent.width
                height: 42
                radius: 21
                color: "#e6ebf3"
                border.color: activeFocus ? "#007aff" : "transparent"
                readonly property real segment: (width - 8)/3
                Keys.onLeftPressed: board.choose(sheet.balls[(sheet.selected+2)%3])
                Keys.onRightPressed: board.choose(sheet.balls[(sheet.selected+1)%3])
                Rectangle {
                    x: 4 + tabs.segment * sheet.selected
                    y: 4
                    width: tabs.segment
                    height: 34
                    radius: 17
                    color: "#ffffff"
                    Behavior on x { SpringAnimation { spring: 4.5; damping: .8; epsilon: .1 } }
                }
                Repeater {
                    model: ["棒球", "网球", "乒乓球"]
                    delegate: Type {
                        required property int index
                        required property string modelData
                        x: 4 + tabs.segment * index
                        width: tabs.segment
                        height: tabs.height
                        text: modelData
                        color: sheet.selected === index ? "#006bdc" : "#38485e"
                        font.weight: sheet.selected === index ? 620 : 480
                        horizontalAlignment: Text.AlignHCenter
                        MouseArea {
                            anchors.fill: parent
                            cursorShape: Qt.PointingHandCursor
                            onClicked: {
                                focusTarget.forceActiveFocus(Qt.MouseFocusReason)
                                board.choose(sheet.balls[parent.index])
                            }
                        }
                    }
                }
            }
            Type { y: 179; height: 24; text: "水平位置"; font.pixelSize: 17; font.weight: 610 }
            Type { y: 205; height: 21; text: "以每格识别到的球心为基准，正数向右，负数向左。"; color: "#52657c" }
            Grid {
                y: 237
                width: parent.width
                columns: 3
                spacing: 8
                Repeater {
                    id: cells
                    model: 9
                    delegate: OffsetField {
                        required property int index
                        fieldIndex: index
                        width: (parent.width - 16)/3
                        height: 48
                    }
                }
            }
            Type { y: 413; height: 43; text: "高度下调"; font.pixelSize: 16; font.weight: 600 }
            OffsetField { id: heightField; x: 84; y: 413; width: 102; height: 43; fieldIndex: 9 }
            Type {
                anchors.right: parent.right
                y: 413
                height: 43
                text: sheet.draft.active ? "抓取 Z   " + sheet.draft.z : ""
                font.pixelSize: 16
                font.weight: 600
                color: sheet.draft.z === "—" ? "#bc2f32" : "#087354"
            }
            Type { y: 464; height: 22; text: "高度下调对本球九格通用。填 0 沿用标定高度，负数向上。"; color: "#52657c" }
            Type { y: 496; height: 42; text: "手指跟随偏差 (°)"; font.pixelSize: 16; font.weight: 600 }
            OffsetField { id: leadField; x: 140; y: 496; width: 102; height: 42; fieldIndex: 10 }
            Type {
                anchors.right: parent.right
                y: 496; height: 42
                color: "#52657c"
                text: sheet.draft.active ? sheet.draft.leadRange : ""
            }
            Type { y: 547; height: 22; text: sheet.draft.active ? sheet.draft.limits : ""; color: "#52657c" }
            Type {
                y: 572
                height: 24
                width: parent.width
                color: sheet.invalid ? "#c82530" : "#52657c"
                text: sheet.invalid ? sheet.draft.error : "切换球种可保留编辑，保存后立即生效。"
                font.weight: sheet.invalid ? 570 : 440
            }
            Pill {
                id: reset
                x: 0; y: 609; width: 148; height: 42
                text: "恢复本球默认值"; kind: "plain"
                onClicked: board.resetOffsets()
            }
            Pill {
                id: cancel
                x: parent.width-232; y: reset.y; width: 90; height: 42
                text: "取消"; kind: "plain"
                onClicked: board.cancelEditor()
            }
            Pill {
                id: save
                x: parent.width-132; y: reset.y; width: 132; height: 42
                text: "保存并应用"; kind: "blue"
                enabled: !!sheet.draft.active && !sheet.invalid
                onClicked: board.commit()
            }
            Rectangle {
                readonly property Item target: reset.activeFocus ? reset : cancel.activeFocus ? cancel : save
                visible: target.activeFocus
                x: target.x - 2; y: target.y - 2
                width: target.width + 4; height: target.height + 4; radius: height/2
                color: "transparent"
                border.color: "#007aff"
            }
        }
    }
}
