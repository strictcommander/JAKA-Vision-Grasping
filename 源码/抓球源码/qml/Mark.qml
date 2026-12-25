import QtQuick
Image {
    id: symbol
    property string icon
    property color ink: "#1c426f"
    readonly property var paths: ({
        "refresh":"M20 6v5h-5 M20 11a8.1 8.1 0 1 0-1 5",
        "logs":"M8 3h7l5 5v11a2 2 0 0 1-2 2H6a2 2 0 0 1-2-2V5a2 2 0 0 1 2-2z M14 3v6h5 M8 12h8m-8 4h6",
        "target":"M12 2v5 M2 12h5 M12 17v5 M17 12h5 M12 4a8 8 0 1 1-.01 0 M12 10a2 2 0 1 1-.01 0",
        "tune":"M3 6h6m5 0h7M3 17h10m5 0h3M11 3.4a2.6 2.6 0 1 0 .01 0M15 14.4a2.6 2.6 0 1 0 .01 0",
        "home":"M3 11l9-8 9 8 M5 10v9a1.5 1.5 0 0 0 1.5 1.5H10v-7h4v7h3.5A1.5 1.5 0 0 0 19 19v-9",
        "camera":"M4 5h10q2 0 2 2v10q0 2-2 2H4q-2 0-2-2V7q0-2 2-2 M16 10l6-4v12l-6-4",
        "save":"M12 2v12m-4-4 4 4 4-4 M4 14v5q0 2 2 2h12q2 0 2-2v-5",
        "check":"M5 12l4.5 5L19 7",
        "chevron":"M5 9l7 7 7-7",
        "pin":"M5 4h14v17l-7-5-7 5z",
        "play":"M7 4.5v15L20 12z",
        "close":"M6 6l12 12M18 6 6 18",
        "hand":"M4 9v-3q0-2 2-2h3M15 4h3q2 0 2 2v3M20 15v3q0 2-2 2h-3M9 20H6q-2 0-2-2v-3M12 8a4 4 0 1 1-.01 0",
        "info":"M12 2a10 10 0 1 0 .01 0M12 11v5m0-9v.2"
    })
    sourceSize: Qt.size(72,72)
    width: 18; height: width; mipmap: true
    source: icon ? "data:image/svg+xml," + encodeURIComponent(
        "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 24 24' width='72' height='72'><path stroke='"
        + ink + "' stroke-width='1.85' stroke-linecap='round' stroke-linejoin='round' fill='"
        + (icon==="play" ? ink : "none") + "' d='" + paths[icon] + "'/></svg>") : ""
}
