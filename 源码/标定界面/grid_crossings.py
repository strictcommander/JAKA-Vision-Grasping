"""在相机原图中寻找九宫格的两条内横线与两条内竖线。"""
from dataclasses import dataclass
from itertools import combinations

import cv2 as cv
import numpy as np
from geometry import GRID_TOLERANCE_MM, table_points
from plane import SIZE


class GridError(ValueError):
    pass


@dataclass
class Stroke:
    abc: np.ndarray
    along: int
    samples: np.ndarray

    def covers(self, a, b):
        # 内交点的两侧必须都有实测线段，不能把纸边、外框或 T 字交点当成十字。
        x, y = sorted((a[self.along], b[self.along]))
        step = y - x
        if step < 20:
            return False
        ends = np.rint(x + step * np.array([-.76, -.10, .10, .90, 1.10, 1.76])).astype(int)
        if ends[0] < 0 or ends[-1] >= len(self.samples):
            return False
        for left, right in ends.reshape(3, 2):
            if self.samples[left:right].mean() < .76:
                return False
        return True


def _lines(gray, axis):
    # 取两侧背景中较暗的一侧计算线对比度，抑制单侧明暗跳变的纸张边界。
    src = gray if axis == 0 else gray.T
    bg = cv.GaussianBlur(src, (3, 3), 1.)
    ridge = np.zeros_like(src)
    ridge[6:-6] = np.minimum(bg[:-12], bg[12:]) - src[6:-6]
    mask = np.uint8(ridge > 6)
    if mask.mean() > .15:
        raise GridError("画面中的密集纹理过多，无法分离网格线。")
    seeds = cv.HoughLinesP(mask*255, 1, np.pi/720, threshold=55,
                           minLineLength=90, maxLineGap=12)
    if seeds is None:
        return []
    segments = seeds.reshape(-1, 4).astype(float)
    segments = sorted(segments, key=lambda s: abs(s[2]-s[0]), reverse=True)
    xs = np.arange(src.shape[1])
    lines = []
    for x0, y0, x1, y1 in segments:
        if abs(x1-x0) <= abs(y1-y0):
            continue
        # 在检测线的法向邻域以灰度差求线心，沿整段做亚像素直线拟合。
        center = np.rint(y0+(xs-x0)*(y1-y0)/(x1-x0)).astype(int)
        strip = np.clip(center[:, None]+np.arange(-4, 5), 0, src.shape[0]-1)
        contrast = ridge[strip, xs[:, None]]
        support = np.flatnonzero(contrast.max(axis=1) > 6)
        for run in np.split(support, np.flatnonzero(np.diff(support) > 12)+1):
            if len(run) < 90 or run[0] > (x0+x1)/2 or run[-1] < (x0+x1)/2:
                continue
            weights = np.maximum(contrast[run]-2, 0)
            yy = (weights * strip[run]).sum(axis=1) / weights.sum(axis=1)
            # Huber 正交回归减小印刷污点和局部遮挡对线心的影响。
            dx, dy, x, y = cv.fitLine(np.float32(np.column_stack((run, yy))),
                                       cv.DIST_HUBER, 0, .01, .001).reshape(-1).astype(float)
            if abs(dx) <= abs(dy):
                continue
            slope = dy/dx
            offset = y-slope*x
            supported = np.zeros(len(xs), bool)
            supported[run] = np.abs(yy - (run*slope+offset)) < 1.6
            if supported[run].mean() < .83:
                continue
            abc = np.array([-slope, 1., -offset] if axis == 0 else [1., -slope, -offset])
            # 同一笔画常有多条霍夫候选；仅在共同支持区内线心重合时去重。
            for line in lines:
                common = np.flatnonzero(supported & line.samples)
                if len(common) >= .8 * min(supported.sum(), line.samples.sum()):
                    ends = common[[0, -1]]
                    separation = (abc[axis]-line.abc[axis])*ends + abc[2]-line.abc[2]
                    if np.max(np.abs(separation)) <= 1:
                        break
            else:
                lines.append(Stroke(abc, axis, supported))
                if len(lines) > 32:
                    raise GridError("画面中直线过多，无法唯一确定九宫格。")
    return lines


def _cross(h, v):
    x, y, w = np.cross(h.abc, v.abc)
    if abs(w) < 1.e-8:
        return None
    return np.array([x/w, y/w])


def detect_grid(frame, plane):
    if frame.shape != (SIZE[1], SIZE[0], 3) or frame.dtype != np.uint8:
        raise GridError("九宫格照片必须是 1280 × 720 原图。")
    src = cv.cvtColor(frame, cv.COLOR_BGR2GRAY).astype(np.float32)
    gray = cv.GaussianBlur(src, (3, 3), .65)
    horiz, vert = _lines(gray, 0), _lines(gray, 1)
    matches = []
    cross = [[_cross(h, v) for v in vert] for h in horiz]
    for i, j in combinations(range(len(horiz)), 2):
        h0, h1 = horiz[i], horiz[j]
        cols = []
        for v, a, b in zip(vert, cross[i], cross[j]):
            if a is not None and b is not None and v.covers(a, b):
                cols.append((a, b))
        for (a, b), (c, d) in combinations(cols, 2):
            if not h0.covers(a, c) or not h1.covers(b, d):
                continue
            corners = np.array([[a,c],[b,d]])
            if corners[0,:,1].mean() > corners[1,:,1].mean():
                corners = corners[::-1]
            if corners[:,0,0].mean() > corners[:,1,0].mean():
                corners = corners[:,::-1]
            pixels = corners.reshape(4,2)
            xy = [plane.at(*p) for p in pixels]
            if any(p is None for p in xy):
                continue
            try:
                table_points(xy)
            except ValueError:
                continue
            tl,tr,bl,br = np.asarray(xy)
            # 在标定后的台面验证两组对边及行列方向，保留实测交点，不套用模板位置。
            right, down = ((tr-tl)+(br-bl))/2, ((bl-tl)+(br-tr))/2
            if np.linalg.norm(tl+br-tr-bl) > GRID_TOLERANCE_MM:
                continue
            if abs(right @ down) > GRID_TOLERANCE_MM*min(np.linalg.norm(right), np.linalg.norm(down)):
                continue
            if matches and np.linalg.norm(matches[0]-pixels, axis=1).max() > 2:
                raise GridError("画面中有多组可能的九宫格交点。")
            matches.append(pixels)
    if not matches:
        raise GridError("未能确认四个完整的内交点。")
    return matches[0].tolist()
