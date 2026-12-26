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
            const items = [cameraField.input, yawField.input, floorField.input, tabs]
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
        readonly property string setting: fieldIndex === -1 ? "cameraHeight"
            : fieldIndex === -2 ? "fingerYaw" : fieldIndex === -3 ? "tipFloor"
            : fieldIndex === 10 ? "closeMaxLead" : ""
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
        Type {
            visible: field.fieldIndex < -1 && !entry.text && !entry.activeFocus
            anchors.centerIn: parent
            text: "未填写"
            color: "#627790"
        }
        TextInput {
            id: entry
            objectName: field.setting || "offset" + field.fieldIndex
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
            Accessible.name: field.setting === "fingerYaw" ? "单指安装角，度，可留空"
                : field.setting === "tipFloor" ? "指尖基准 Z，毫米，可留空"
                : field.setting === "cameraHeight" ? "摄像头高度，毫米"
                : field.setting === "closeMaxLead" ? "手指跟随偏差，度" : field.numbered
                ? "第 " + (field.fieldIndex+1) + " 格水平右移量，毫米" : "高度下调，毫米"
            // 完整保留编辑中的空串、负号和小数，由原有偏移校验决定是否可保存。
            text: !board.editor.active ? "" : field.setting ? board.editor[field.setting]
                : board.editor.fields[field.fieldIndex]
            onTextEdited: {
                if (field.setting) board[field.setting](text)
                else board.offset(field.fieldIndex, text)
            }
            onActiveFocusChanged: if (activeFocus) selectAll()
            onAccepted: focusTarget.forceActiveFocus()
        }
    }

    Item {
        anchors.centerIn: parent
        width: 900
        height: 650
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
            Item {
                width: 322
                height: parent.height
                Type { y: 64; height: 42; text: "三球共用"; font.pixelSize: 18; font.weight: 650 }
                Type { y: 122; height: 42; text: "摄像头高度"; font.pixelSize: 16; font.weight: 600 }
                OffsetField { id: cameraField; anchors.right: parent.right; y: 122; width: 134; height: 42; fieldIndex: -1 }
                Type { y: 169; height: 22; text: "摄像头光心到台面的距离。"; color: "#52657c" }

                Type { y: 210; height: 42; text: "单指安装角 (°)"; font.pixelSize: 16; font.weight: 600 }
                OffsetField { id: yawField; anchors.right: parent.right; y: 210; width: 134; height: 42; fieldIndex: -2 }
                Type {
                    y: 258; height: 44; lineHeight: 1.18; color: "#52657c"
                    text: "从三指中心指向单指，以工具 +X 为 0°，\n向 +Y 旋转为正。范围 −180° 到 180°。"
                }
                Type {
                    y: 306; height: 44; lineHeight: 1.18; color: "#52657c"
                    text: "留空时按所有方向的外廓避让，\n不利用指缝避球。"
                }

                Type { y: 369; height: 42; text: "指尖基准 Z"; font.pixelSize: 16; font.weight: 600 }
                OffsetField { id: floorField; anchors.right: parent.right; y: 369; width: 134; height: 42; fieldIndex: -3 }
                Type {
                    y: 417; height: 66; lineHeight: 1.18; color: "#52657c"
                    text: "手腕竖直、三指张开时，按下式计算。\n指尖基准 Z = 抓取 Z − 最低指尖离桌高度\n可填负值，无需让指尖碰桌。"
                }
                Type { y: 488; height: 22; color: "#52657c"; text: "留空时只规划竖直抓取，禁止倾斜。" }
                Type {
                    y: 541; height: 30; color: "#915013"; font.weight: 550
                    text: sheet.draft.estimated ? "安装角和指尖基准的默认值为估计值，请核对。" : ""
                }
            }
            Rectangle { x: 346; y: 74; width: 1; height: 496; color: "#cbd5e4" }
            Item {
                id: ballSettings
                width: 478; height: parent.height
                anchors.right: parent.right
                Type { y: 64; height: 42; text: "按球种设置"; font.pixelSize: 18; font.weight: 650 }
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
                        objectName: "offsetSelection"
                        x: 4 + tabs.segment * sheet.selected
                        y: 4
                        width: tabs.segment
                        height: 34
                        radius: 17
                        color: "#ffffff"
                        // 连续切换时从当前位置转向新目标，不沿用上次的弹簧速度。
                        Behavior on x { NumberAnimation { duration: 220; easing.type: Easing.OutQuad } }
                    }
                    Repeater {
                        model: ["棒球", "网球", "乒乓球"]
                        delegate: Type {
                            required property int index
                            required property string modelData
                            objectName: "offsetTab" + index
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
            }
            Type {
                objectName: "offsetFeedback"
                x: ballSettings.x
                y: 547
                height: 22
                width: ballSettings.width
                color: sheet.invalid ? "#c82530" : "#52657c"
                text: sheet.draft.active ? (sheet.draft.error || sheet.draft.limits) : ""
                font.weight: sheet.invalid ? 570 : 440
            }
            Pill {
                id: reset
                x: ballSettings.x; y: 585; width: 148; height: 42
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
                objectName: "offsetSave"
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
