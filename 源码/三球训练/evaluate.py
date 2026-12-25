"""用同一批留出帧，按台面标定的置信度逐框对照。"""

import csv
import json
import sys
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

work = Path(sys.argv[1]).resolve()
model = Path(sys.argv[2]).resolve(strict=True)
out = work / sys.argv[3]
split = sys.argv[4]
if split not in ("val", "test"):
    raise ValueError(split)
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "台面标定源码"))
from vision import Detector, CONFIDENCE

if model.suffix == ".pt":
    from ultralytics import YOLO
    net = YOLO(model)
    assert net.names == {0: "tennis", 1: "pingpong", 2: "baseball"}

    def predict(frame):
        return net.predict(frame, device="cpu", imgsz=640, conf=CONFIDENCE, save=False,
                           verbose=False)[0].boxes.data.cpu().numpy()
elif model.suffix == ".onnx":
    predict = Detector(model).predict
else:
    raise ValueError(model)
out.mkdir(exist_ok=False)
data = work / "dataset"


def iou(a, b):
    lo = np.maximum(a[:2], b[:2])
    hi = np.minimum(a[2:4], b[2:4])
    overlap = np.maximum(hi-lo, 0).prod()
    return float(overlap / ((a[2:4]-a[:2]).prod() + (b[2:4]-b[:2]).prod() - overlap))


summary = [Counter(tp=0, fp=0, fn=0) for _ in range(3)]
review = []
overlap, detections = [], []
for path in sorted((data/"images"/split).glob("*.jpg")):
    # 将录像画面缩放到外接相机在程序中使用的 1280×720 规格。
    original = cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_COLOR)
    frame = cv2.resize(original, (1280, 720), interpolation=cv2.INTER_AREA)
    labels = []
    for row in (data/"labels"/split/(path.stem+".txt")).read_text().splitlines():
        k,x,y,w,h = map(float, row.split())
        labels.append((int(k), np.array([(x-w/2)*1280, (y-h/2)*720, (x+w/2)*1280, (y+h/2)*720])))
    assert labels
    # 同类、交并比至少 0.5，按置信度从高到低一对一匹配。
    for box in sorted(predict(frame), key=lambda b: -b[4]):
        cls = int(box[5])
        best, idx = max(((iou(box,b),j) for j,(k,b) in enumerate(labels) if cls==k), default=(0.,-1))
        hit = best >= 0.5
        if hit:
            labels.pop(idx)
            overlap.append(best)
        summary[cls]["tp" if hit else "fp"] += 1
        detections.append([path.stem,cls,*box[:5],best,"TP" if hit else "FP"])
        color = (15,185,40) if hit else (0,0,255)
        x,y,u,v = np.rint(box[:4]).astype(int)
        cv2.rectangle(frame,(x,y),(u,v),color,3)
        caption = ("tennis","pingpong","baseball")[cls] + f" {box[4]:.2f}"
        cv2.putText(frame,caption,(max(0,min(x,1010)),max(24,y-5)),0,.9,color,3,cv2.LINE_AA)
    for cls,b in labels:
        summary[cls]["fn"] += 1
        detections.append([path.stem,cls,*b,"","","FN"])
        x,y,u,v = np.rint(b).astype(int)
        cv2.rectangle(frame,(x,y),(u,v),(0,128,255),4)
    cv2.putText(frame,path.stem,(10,40),0,1,(150,0,100),3)
    review.append(cv2.resize(frame,(512,288),interpolation=cv2.INTER_AREA))

total = {key: sum(row[key] for row in summary) for key in ("tp","fp","fn")}
result = {"frames":len(review), "split":split, "confidence":CONFIDENCE,"iou_threshold":0.5,
          "model":model.name, "counts":total, "by_class":summary,
          "matched_mean_iou":float(np.mean(overlap)) if overlap else None}
print(result)
(out/"summary.json").write_text(json.dumps(result,indent=2), encoding="utf-8")
with (out/"boxes.csv").open("x",encoding="utf-8",newline="") as f:
    writer=csv.writer(f)
    writer.writerow(["frame","cls","x1","y1","x2","y2","score","iou","match"])
    writer.writerows(detections)
if len(review)%2:
    review.append(np.zeros_like(review[0]))
sheet=np.vstack([np.hstack(review[j:j+2]) for j in range(0,len(review),2)])
cv2.imencode(".jpg",sheet,[cv2.IMWRITE_JPEG_QUALITY,92])[1].tofile(out/"review.jpg")
