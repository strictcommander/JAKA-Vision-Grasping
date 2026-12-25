import QtQuick
import QtQuick.Effects
import QtQuick.Window

Window {
    id: win
    property var stateData: desk.ui
    property alias paper: texture
    property alias softPaper: softTexture
    property alias sheet: stage
    default property alias pageContent: stage.data
    visible: false
    width: Math.min(1460, Math.round(Screen.desktopAvailableWidth*.96))
    height: Math.min(918, Math.round(Screen.desktopAvailableHeight*.94))
    minimumWidth: Math.min(1050, Math.round(Screen.desktopAvailableWidth*.92))
    minimumHeight: Math.min(704, Math.round(Screen.desktopAvailableHeight*.88))
    color: "#dfeeff"
    onClosing: e => { e.accepted = false; desk.close() }

    property Item background: Item {
        id: stage
        parent: win.contentItem
        property real zoom: Math.min(1, win.width/1200, win.height/850)
        width: win.width/zoom; height: win.height/zoom
        scale: zoom; transformOrigin: Item.TopLeft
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
            id: texture; anchors.fill: parent; sourceItem: sky
            hideSource: true; live: true; smooth: true
        }
        MultiEffect {
            id: softTexture; anchors.fill: parent; visible: false
            source: texture; autoPaddingEnabled: false
            blurEnabled: true; blurMax: 32; blur: 1
            layer.enabled: true; layer.smooth: true
        }
        Rectangle {
            width: parent.width; height: 110
            gradient: Gradient {
                GradientStop { position: 0; color: "#860d1d39" }
                GradientStop { position: 1; color: "#000d1d39" }
            }
        }
        MouseArea { anchors.fill: parent; onPressed: stage.forceActiveFocus() }
    }
}
