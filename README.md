# JAKA Vision Grasping · 三指机械手视觉抓球

一台固定相机俯拍九宫格，棒球、网球和乒乓球各占一格。操作者可以点选其中一个球，也可以让 JAKA 六轴机械臂和 DexHand-021S 三指手按顺序抓取。球在格内移动时，抓取点跟着球心变化。

[![三球识别、格位详情和参数设置的离线演示](docs/dashboard.gif)](docs/dashboard.png)

[查看高清界面](docs/dashboard.png) · [运行离线测试](#运行离线测试) · [标定、模型与打包](docs/setup.md)

演示中的检测框和置信度来自实拍画面的离线推理。格号、机械臂坐标和控制参数使用模拟值。

## 手腕转动后，怎样让三根手指仍然对准球心？

机械臂报告的工具中心与三根手指围成的中心有一段偏移。手腕转动时，这段偏移在桌面上的方向也会改变。直接给每个目标加上相同的水平修正量，换个手腕朝向就会抓偏。

[联合标定](源码/联合标定源码/geometry.py)用五个点解决这个问题。先用棋盘格把图像像素换成桌面坐标。再保持手指开合和中心高度一致，用不同的手腕朝向对准前四个点，同时求出桌面到机械臂的坐标变换和三指中心相对工具的偏移。最后留出右下角的第五点，单独检查误差。

[路径规划](源码/抓球源码/pick_task.py)按实际球心、球种和手腕姿态计算抓取点，检查去程、下降、抬升及回程。手指收紧后，[三指控制](源码/抓球源码/grip_motion.py)分别检查各指的角度和电流反馈。三指受阻只能说明收紧条件满足，球仍可能在回程中掉落。

## 识别效果

原模型把橙色乒乓球看成了网球，还把画面右侧的纸盒识别成棒球。用台面实拍数据重新训练后，下图中的两处误判都消失了。

![同一画面在训练前后的识别结果](docs/comparison.jpg)

两版模型用同一段录像中留出的 11 帧评估，共 33 个标注目标。检测置信度须大于 0.70，同类别的检测框和标注框按交并比至少 0.50 一一匹配。

| 模型 | 正确检出 | 误检 | 漏检 | 逐框记录 |
| --- | ---: | ---: | ---: | --- |
| [原模型](docs/evaluation/baseline/summary.json) | 32 | 12 | 1 | [CSV](docs/evaluation/baseline/boxes.csv) |
| [台面微调后](docs/evaluation/retrained/summary.json) | 33 | 0 | 0 | [CSV](docs/evaluation/retrained/boxes.csv) |

这组结果只覆盖同一场景的留出帧。实机抓取做过现场试验，现有记录不足以统计实际提球成功率。

## 运行离线测试

使用 Windows x64、Python 3.12 和带图形桌面的会话。在仓库根目录打开 PowerShell，运行以下命令。测试使用模拟设备和临时文件，无需相机、机械臂、模型权重或厂商 SDK。

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -B run_tests.py
```

[九宫格测试](源码/抓球源码/test_layouts.py)遍历 9 × 8 × 7 = 504 种三球摆法，每种依次选三个目标，共检查 1,512 次往返规划。测试使用理想化工作空间，实机可达性还取决于关节限位、姿态和现场标定。

## 源码入口

| 目录 | 从哪里读 |
| --- | --- |
| [抓球源码](源码/抓球源码) | `pick_qt.py` 和 `qml/` 是界面，`pick_auto.py` 安排抓取顺序，`arm_motion.py` 负责运动学预检和运动监控 |
| [一体标定源码](源码/一体标定源码) | `integrated_app.py` 串起棋盘格、机械臂对点和误差复核 |
| [台面标定源码](源码/台面标定源码) | `plane.py` 建立平面映射，`vision.py` 识别球，`heights.py` 和 `hand.py` 记录抓取高度与手指反馈 |
| [联合标定源码](源码/联合标定源码) | `geometry.py` 求三指中心偏移，`registration.py` 管理对点和标定结果 |
| [三球训练](源码/三球训练) | `prepare.py` 按时间划分数据，`train.py` 微调模型，`evaluate.py` 对照标注逐框评估 |

自动抓取不会主动绕开旁球或周围障碍物。实机运行前请阅读[设备与现场条件](docs/setup.md)，重新标定并核对整条路径。

项目源码采用 [MIT 许可证](LICENSE)。随附的 [Inter](源码/抓球源码/qml/fonts/Inter-OFL.txt) 和 [Noto Sans SC](源码/抓球源码/qml/fonts/NotoSansSC-OFL.txt) 字体各自保留 SIL Open Font License。
