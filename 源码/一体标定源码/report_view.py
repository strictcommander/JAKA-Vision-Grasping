"""展示当前正式结果的右下点验证和五点留出复核。"""

from datetime import datetime
import json
import tkinter as tk

import numpy as np

from geometry import ERROR_MM
from joint_app import BG, BLUE, DIM, GREEN, INK, RED, TINT, WHITE
from quality import assess
from registration import NAMES

AMBER = "#9b5000"


def _over(value):
    return value > ERROR_MM + 1e-9


def render(app):
    area, p, label = app.report_body, app.p, app.text
    for widget in area.winfo_children():
        widget.destroy()
    s = app.session
    pad = tk.Frame(area, bg=BG)
    pad.pack(fill="both", expand=True, padx=p(19), pady=p(17))
    if not s or not s.result:
        label(pad,"等待机械臂对点",21,INK,True).pack(anchor="w",pady=p(20))
        label(pad,"请先记录五个位置并完成计算，再查看误差。",15,DIM).pack(anchor="w")
        app.button(pad,"去记录点位",lambda: app.switch(1), True).pack(anchor="w",pady=p(15))
        return
    r = s.result
    confirmed = r.get("error_confirmed") is True
    try:
        s.check()
        data = json.loads(s.previous.read_text(encoding="utf-8"))
        saved = datetime.fromisoformat(data["saved_at"]).strftime("%Y-%m-%d   %H:%M:%S")
        review = assess(s)
    except Exception as exc:
        label(pad,"复核未完成",21,RED,True).pack(anchor="w",pady=p(20))
        label(pad,str(exc),15,INK,wraplength=p(940)).pack(anchor="w")
        return
    held = review["held_out_mm"]
    check = review["check_mm"]
    points = np.asarray(s.table())
    header = tk.Frame(pad, bg=BG)
    header.pack(fill="x",pady=(p(3),p(13)))
    title = "联合标定超限，已人工确认" if confirmed else "联合标定通过"
    label(header,title,22,AMBER if confirmed else GREEN,True).pack(side="left")
    label(header,f"{saved}     ·     工具 {r['current_tool_id']}    用户坐标系 {r['current_user_id']}",
          14,DIM).pack(side="left",padx=p(20))
    label(header,f"验收上限    {ERROR_MM:.1f} mm",14,INK,True).pack(side="right")

    metrics = tk.Frame(pad,bg=WHITE)
    metrics.pack(fill="x")
    for i,(title,num) in enumerate((("棋盘格均方根误差",s.plane.rms),("联合拟合均方根误差",r["rms_mm"]),
                                   ("拟合最大误差",r["max_mm"]),("右下点验证误差",check))):
        metrics.columnconfigure(i,weight=1,uniform="metrics")
        field = tk.Frame(metrics,bg=WHITE)
        field.grid(row=0,column=i,sticky="nsew",padx=p(18),pady=p(13))
        label(field,title,14,DIM).pack(anchor="w")
        # 棋盘格有独立的验收条件，联合标定的限值只用于右侧三项。
        color = AMBER if i != 0 and _over(num) else BLUE if i==3 else INK
        label(field,f"{num:.3f} mm",24,color,True).pack(anchor="w",pady=(p(4),0))

    # 右下点是正式验证点，其他四次留出只作补充复核。
    bottom = tk.Frame(pad,bg=WHITE)
    bottom.pack(side="bottom",fill="x")
    reference_warning = _over(max(held[:4]))
    if confirmed:
        verdict = f"联合标定误差超过 {ERROR_MM:g} mm，已人工确认保存。"
    elif reference_warning:
        verdict = "正式标定已通过，部分点的留出误差超过参考值。"
    else:
        verdict = "当前标定的拟合误差和五点留出误差均在限值内。"
    color = AMBER if confirmed or reference_warning else GREEN
    label(bottom,verdict,15,color,True).pack(anchor="w",padx=p(18),pady=(p(12),p(4)))
    width, height = np.ptp(points,axis=0)
    label(bottom,f"对点范围约 {width:.0f} × {height:.0f} mm    ·    以中心点手腕姿态为准    ·    "
          f"三指中心高度差 {r['z_span_mm']:.3f} mm    ·    尚未验证实际抓球精度",13,DIM).pack(
              anchor="w",padx=p(18),pady=(0,p(12)))
    body = tk.Frame(pad,bg=BG)
    body.pack(fill="both",expand=True,pady=p(14))
    side = tk.Frame(body,bg=WHITE,width=p(326))
    side.pack(side="right",fill="y",padx=(p(14),0))
    side.pack_propagate(False)
    label(side,"右下点独立验证",18,INK,True).pack(anchor="w",padx=p(17),pady=(p(16),p(5)))
    label(side,"右下点不参与拟合。以下为换算到中心点手腕姿态的末端坐标，单位为毫米。",
          13,DIM,wraplength=p(288)).pack(anchor="w",padx=p(17))
    predicted = (np.asarray(r["matrix_mm"]) @ [*points[4], 1.])[:2]
    measured = np.asarray(r["reference_positions_mm"][4][:2])
    for name,xy,ink in (("预测 X / Y",predicted,INK), ("实测 X / Y",measured,INK),
                        ("预测减实测",predicted-measured,AMBER if _over(check) else INK)):
        row = tk.Frame(side,bg=WHITE)
        row.pack(fill="x",padx=p(17),pady=(p(16),0))
        label(row,name,13,DIM).pack(side="left")
        label(row,f"{xy[0]:.3f} / {xy[1]:.3f}",14,ink,True).pack(side="right")
    check_color = AMBER if _over(check) else BLUE if confirmed else GREEN
    label(side,f"验证误差    {check:.3f} mm",16,check_color,True).pack(anchor="w",padx=p(17),pady=p(18))

    box = tk.Frame(body,bg=WHITE)
    box.pack(fill="both",expand=True)
    label(box,"五点留出复核",18,INK,True).pack(anchor="w",padx=p(17),pady=(p(16),p(8)))
    label(box,"用其余四点预测留出点。右下点用于独立验证，其他四点的留出误差仅供参考。",
          13,DIM,wraplength=p(565)).pack(anchor="w",padx=p(17))
    table = tk.Frame(box,bg=WHITE)
    table.pack(fill="both",expand=True,padx=p(15),pady=p(13))
    titles = ("点位","桌面 X / Y  (mm)","本次偏差 (mm)","留出误差 (mm)")
    for j,title in enumerate(titles):
        table.columnconfigure(j,weight=1)
        hdr=label(table,"  "+title,13,DIM,True)
        hdr.configure(bg=BG,pady=p(7))
        hdr.grid(row=0,column=j,sticky="nsew")
    for i,(name,xy,num,held_error) in enumerate(zip(NAMES,points,r["errors_mm"],held)):
        table.rowconfigure(i+1,weight=1)
        values = (name+(" · 验证" if i==4 else ""),"%.2f / %.2f"%tuple(xy),f"{num:.3f}",f"{held_error:.3f}")
        for j,value in enumerate(values):
            over = (j==2 and _over(num)) or (j==3 and _over(held_error))
            ink = AMBER if over else BLUE if i==4 else INK
            item=label(table,"  "+value,14,ink,j in (0,3))
            item.config(bg=TINT if i==4 else WHITE)
            item.grid(row=i+1,column=j,sticky="nsew")
