[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidateSet('table', 'joint', 'integrated', 'picker')][string]$Target,
    [string]$WorkDir = (Join-Path (Split-Path -Parent $PSScriptRoot) 'build'),
    [string]$OutputDir = (Join-Path (Split-Path -Parent $PSScriptRoot) 'dist')
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$python = Join-Path $root '.venv\Scripts\python.exe'
$work = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($WorkDir)
$out = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDir)
$table = Join-Path $PSScriptRoot '台面标定源码'
$joint = Join-Path $PSScriptRoot '联合标定源码'
$integrated = Join-Path $PSScriptRoot '一体标定源码'
$picker = Join-Path $PSScriptRoot '抓球源码'
$cal = Join-Path $PSScriptRoot '标定界面'
$qml = Join-Path $picker 'qml'
$icon = Join-Path $table 'app.ico'
switch ($Target) {
    'table' {
        $name = '台面标定'
        $entry = Join-Path $cal 'table_qt.py'
        $icon = Join-Path $cal 'table.ico'
    }
    'joint' {
        $name = '桌面机械臂联合标定'
        $entry = Join-Path $joint 'joint_app.py'
    }
    'integrated' {
        $name = '棋盘格与机械臂标定'
        $entry = Join-Path $cal 'board_qt.py'
        $icon = Join-Path $cal 'board.ico'
    }
    'picker' {
        $name = '智能抓球'
        $entry = Join-Path $picker 'pick_qt.py'
        $icon = Join-Path $qml 'picker.ico'
    }
}
$exe = Join-Path $out "$name.exe"
if (Test-Path -LiteralPath $exe) { throw "已存在，不覆盖 $exe" }

# 联合标定和一体标定只读机械臂位姿，不依赖模型或厂商运动库。
$required = @($python, $entry, $icon, "$table\heights.py", "$table\plane.py")
$modules = @('PyInstaller', 'tkinter', 'numpy', 'cv2', 'PIL.ImageTk')
$options = @('--onefile', '--windowed', '--noupx', '--name', $name, '--icon', $icon,
             '--paths', $table, '--paths', $joint, '--paths', $integrated)
if ($Target -eq 'joint') { $options += @('--add-data', "${icon}:.") }
if ($Target -in 'table', 'integrated') {
    $pages = @('Action.qml','Tool.qml','Metric.qml','Monitor.qml','Segment.qml','Shell.qml','GridSwitch.qml')
    $assets = @('Glass.qml','Mark.qml','Pill.qml','Plate.qml','Type.qml','glass.frag.qsb')
    if ($Target -eq 'table') {
        $pages += @('Table.qml','Details.qml','table.ico')
        $assets += @('baseball.svg','tennis.svg','pingpong.svg')
    } else {
        $pages += @('Board.qml','Review.qml','board.ico')
    }
    $modules += 'PIL.ImageQt'
    foreach ($page in $pages) {
        $required += "$cal\$page"
        $options += @('--add-data', "$cal\$($page):标定界面")
    }
    foreach ($asset in $assets) {
        $required += "$qml\$asset"
        $options += @('--add-data', "$qml\$($asset):抓球源码/qml")
    }
    $required += @("$qml\fonts\Inter.ttf", "$qml\fonts\NotoSansSC.ttf")
    $options += @('--add-data', "$qml\fonts:抓球源码/qml/fonts")
}
if ($Target -in 'table', 'picker') {
    $model = Join-Path $root '识别模型\balls.onnx'
    $hand = Join-Path $root 'vendor\dexhand'
    $required += @($model, "$hand\dexhand.dll", "$hand\zlgcan.dll", "$hand\kerneldlls\USBCANFD.dll")
    $modules += 'onnxruntime'
    $options += @('--add-data', "${model}:.", '--add-data', "$hand\dexhand.dll:hand_sdk",
                  '--add-data', "$hand\zlgcan.dll:hand_sdk", '--add-data', "$hand\kerneldlls:hand_sdk/kerneldlls")
}
if ($Target -eq 'picker') {
    $jaka = Join-Path $root 'vendor\jaka\jakaAPI.dll'
    $required += @($jaka, "$qml\Main.qml", "$qml\glass.frag.qsb", "$qml\fonts\Inter.ttf", "$qml\fonts\NotoSansSC.ttf")
    $options += @('--add-data', "${qml}:qml", '--add-binary', "${jaka}:.")
}
if ($Target -ne 'joint') {
    foreach ($qt in 'QtCore', 'QtGui', 'QtWidgets', 'QtQml', 'QtQuick', 'QtQuickControls2', 'QtSvg') {
        $modules += "PySide6.$qt"
        $options += @('--hidden-import', "PySide6.$qt")
    }
}
foreach ($file in $required) {
    if (-not (Test-Path -LiteralPath $file -PathType Leaf)) { throw "缺少文件 $file" }
}
foreach ($module in 'torch', 'torchvision', 'torchaudio', 'onnx', 'scipy', 'matplotlib',
                     'ultralytics', 'pandas', 'pytest', 'IPython', 'PySide6.QtWebEngineCore', 'PySide6.QtWebEngineQuick') {
    $options += @('--exclude-module', $module)
}

# 不安装或更新依赖。打包前在项目虚拟环境中检查所有第三方导入。
& $python -I -B -c ('import ' + ($modules -join ', '))
if ($LASTEXITCODE -ne 0) { throw '请检查 .venv 中的打包依赖。' }
$stage = Join-Path $work ($Target + '_' + [guid]::NewGuid().ToString('N'))
[void][IO.Directory]::CreateDirectory($stage)
$options += @('--specpath', $stage, '--workpath', (Join-Path $stage 'work'),
              '--distpath', (Join-Path $stage 'dist'))
$settings = @{
    PYTHONPATH = $null
    PYTHONNOUSERSITE = '1'
    PYTHONUTF8 = '1'
    PYTHONDONTWRITEBYTECODE = '1'
    TEMP = $stage
    TMP = $stage
    PYINSTALLER_CONFIG_DIR = (Join-Path $stage 'cache')
}
$previous = @{}
try {
    foreach ($key in $settings.Keys) {
        $previous[$key] = [Environment]::GetEnvironmentVariable($key)
        [Environment]::SetEnvironmentVariable($key, $settings[$key])
    }
    & $python -B -m PyInstaller @options $entry
    if ($LASTEXITCODE -ne 0) { throw "$name 打包失败。" }

    # 读取归档目录，不启动程序或连接设备。
    $built = Join-Path $stage "dist\$name.exe"
    $verify = @"
from pathlib import Path
import sys
from PyInstaller.archive.readers import CArchiveReader

archive, target, source = sys.argv[1:]
files = {Path(item).as_posix() for item in CArchiveReader(archive).toc}
required = {'app.ico'} if target == 'joint' else set()
if target in ('table', 'integrated'):
    required.update(('标定界面/Shell.qml', '标定界面/Monitor.qml', '抓球源码/qml/glass.frag.qsb',
                     '抓球源码/qml/fonts/Inter.ttf', '抓球源码/qml/fonts/NotoSansSC.ttf',
                     'PySide6/qml/QtQuick/Effects/qmldir'))
    required.update(('标定界面/Table.qml','标定界面/table.ico') if target == 'table' else
                    ('标定界面/Board.qml', '标定界面/Review.qml', '标定界面/board.ico'))
if target in ('table', 'picker'):
    required.update(('balls.onnx', 'hand_sdk/dexhand.dll', 'hand_sdk/zlgcan.dll',
                     'hand_sdk/kerneldlls/USBCANFD.dll'))
if target == 'picker':
    qml = Path(source) / 'qml'
    required.update(p.relative_to(qml.parent).as_posix() for p in qml.rglob('*') if p.is_file())
    required.add('jakaAPI.dll')
if target != 'joint':
    required.update(('PySide6/plugins/platforms/qwindows.dll',
                     'PySide6/plugins/imageformats/qico.dll', 'PySide6/plugins/imageformats/qsvg.dll'))
    for module in ('QtQml', 'QtQml/Models', 'QtQml/WorkerScript', 'QtQuick', 'QtQuick/Window',
                   'QtQuick/Layouts', 'QtQuick/Templates', 'QtQuick/Controls/Basic'):
        folder = 'PySide6/qml/' + module
        required.add(folder + '/qmldir')
        if not any(item.endswith('.dll') and item.rpartition('/')[0] == folder for item in files):
            raise SystemExit('缺少 QML 插件 ' + module)
missing = required - files
if missing:
    raise SystemExit('成品缺少文件 ' + ', '.join(sorted(missing)))
"@
    & $python -B -c $verify $built $Target $picker
    if ($LASTEXITCODE -ne 0) { throw '打包内容检查未通过。' }
    [void][IO.Directory]::CreateDirectory($out)
    [IO.File]::Move($built, $exe)
    Get-Item -LiteralPath $exe
} finally {
    foreach ($key in $previous.Keys) {
        [Environment]::SetEnvironmentVariable($key, $previous[$key])
    }
}
