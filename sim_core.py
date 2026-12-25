"""纯跟踪与运动学单车模型。几何和时间常数为教学示例。"""
from __future__ import annotations

import math
import random
import sys
from collections import deque
from dataclasses import dataclass

WHEELBASE = 0.30
LANE_WIDTH = 0.60
STEER_MAX = 35.0
DS = 0.02
BASE_DT = 0.005
VISION_EVERY = 4
SPEED_TAU = 0.18


def clamp(v, lo, hi):
    return max(lo, min(v, hi))


@dataclass
class Params:
    Ld: float = 0.70          # 前瞻距离 / m
    speed: float = 1.4        # 目标速度 / (m/s)
    tau: float = 0.08         # 转向响应时间常数 / s
    noise: float = 0.50       # 转向测量噪声标准差 / 度
    rate: float = 240.0       # 指令变化率上限 / (度/s)


@dataclass
class Track:
    name: str
    closed: bool
    pts: list
    cum: list
    total: float
    start: tuple = (0.0, 0.0)
    start_theta: float = 0.0

    def __len__(self):
        return len(self.pts)

    def wrap(self, i):
        n = len(self.pts)
        return i % n if self.closed else max(0, min(n - 1, i))

    def tangent(self, i):
        n = len(self.pts)
        a = self.wrap(i - 1)
        b = self.wrap(i + 1)
        dx = self.pts[b][0] - self.pts[a][0]
        dy = self.pts[b][1] - self.pts[a][1]
        d = math.hypot(dx, dy) or 1.0
        return dx / d, dy / d

    def curvature(self, i):
        i0, i2 = self.wrap(i - 3), self.wrap(i + 3)
        x0, y0 = self.pts[i0]
        x1, y1 = self.pts[self.wrap(i)]
        x2, y2 = self.pts[i2]
        a1 = math.atan2(y1 - y0, x1 - x0)
        a2 = math.atan2(y2 - y1, x2 - x1)
        da = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
        s = math.hypot(x2 - x0, y2 - y0) or 1e-6
        return abs(da) / s


def _resample(dense, closed):
    """把密折线按 DS 等距重采样。"""
    seg = []
    total = 0.0
    n = len(dense)
    for i in range(n - (0 if closed else 1)):
        a, b = dense[i], dense[(i + 1) % n]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        seg.append((a, b, d))
        total += d
    count = max(2, int(total / DS) + int(not closed))
    pts, cum = [], []
    s_target, k = 0.0, 0
    acc = 0.0
    for i in range(count):
        while k < len(seg) and acc + seg[k][2] < s_target:
            acc += seg[k][2]
            k += 1
        if k >= len(seg):
            break
        a, b, d = seg[k]
        u = (s_target - acc) / d if d > 1e-9 else 0.0
        pts.append((a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u))
        cum.append(s_target)
        s_target += DS
    return pts, cum, (cum[-1] if cum else 0.0)


def _start_theta(dense, closed):
    a, b = dense[0], dense[1 if not closed else -1]
    if closed:
        a, b = dense[-1], dense[0]
    return math.atan2(b[1] - a[1], b[0] - a[0])


def _straight():
    dense = [(x * 0.05, 0.0) for x in range(161)]  # 0..8 m
    pts, cum, total = _resample(dense, False)
    return Track("直道 8m", False, pts, cum, total,
                 start=pts[0], start_theta=0.0)


def _s_curve():
    dense = [(x * 0.02, math.sin(2 * math.pi * (x * 0.02) / 6.0)) for x in range(601)]  # 0..12 m
    pts, cum, total = _resample(dense, False)
    return Track("S 弯", False, pts, cum, total,
                 start=pts[0], start_theta=_start_theta(dense, False))


def _oval():
    dense = [(4.0 * math.cos(t), 1.5 * math.sin(t))
             for t in (2 * math.pi * i / 4000 for i in range(4000))]
    pts, cum, total = _resample(dense, True)
    return Track("大回环", True, pts, cum, total,
                 start=pts[0], start_theta=_start_theta(dense, True))


def _fig8():
    dense = [(3.0 * math.cos(t), 2.0 * math.sin(t) * math.cos(t))
             for t in (2 * math.pi * i / 4000 for i in range(4000))]
    pts, cum, total = _resample(dense, True)
    return Track("8 字", True, pts, cum, total,
                 start=pts[0], start_theta=_start_theta(dense, True))


def build_track(name):
    return {"直道 8m": _straight, "S 弯": _s_curve, "大回环": _oval, "8 字": _fig8}[name]()


TRACK_NAMES = ["直道 8m", "S 弯", "大回环", "8 字"]


class Sim:
    def __init__(self, track, params):
        self.track = track
        self.params = params
        self.samples = deque(maxlen=1000)
        self.reset()

    # ---------------- 初始化 ----------------
    def reset(self):
        tr = self.track
        self.x, self.y = tr.start
        self.theta = tr.start_theta
        self.v = 0.0
        self.v_target = 0.0
        self.out = 0.0
        self.steer = 0.0          # 实际舵角（一阶惯性）
        self.pure = 0.0           # 原始纯跟踪角
        self.target = 0.0
        self.lat = 0.0
        self.straight = True
        self.t = 0.0
        self.base_count = 0
        self.finished = False
        self.distance = 0.0
        self.max_lat = 0.0
        self.sum_lat = 0.0
        self.n_lat = 0
        self.max_out = 0.0
        self.max_steer = 0.0
        self.trace = [(self.x, self.y)]
        self.preview = (self.x, self.y)
        self.preview_i = 0
        self._acc = 0.0
        self.rng = random.Random(1234)  # 固定种子：同参数基线/扫描可比
        # 起点附近找最近中心线
        self.nearest_i = min(
            range(len(tr.pts)),
            key=lambda i: (tr.pts[i][0] - self.x) ** 2 + (tr.pts[i][1] - self.y) ** 2)
        self.samples.clear()
        self._vision_tick()

    # ---------------- 几何 ----------------
    def _nearest(self):
        tr, n = self.track, len(self.track.pts)
        best, bd = self.nearest_i, 1e18
        for k in range(-40, 41):
            i = tr.wrap(self.nearest_i + k)
            px, py = tr.pts[i]
            d = (px - self.x) ** 2 + (py - self.y) ** 2
            if d < bd:
                bd, best = d, i
        self.nearest_i = best
        return best

    def _preview(self, ni):
        """向前沿中心线找与后轴距离最接近 Ld 的点（只在向前窗口里找）。"""
        tr, n = self.track, len(self.track.pts)
        steps = max(2, int((self.params.Ld + 2.0) / DS))
        best, bd, bestxy = ni, 1e18, tr.pts[ni]
        for k in range(steps + 1):
            i = tr.wrap(ni + k) if tr.closed else min(ni + k, n - 1)
            px, py = tr.pts[i]
            d = math.hypot(px - self.x, py - self.y)
            e = abs(d - self.params.Ld)
            if e < bd:
                bd, best, bestxy = e, i, (px, py)
            if (not tr.closed) and i == n - 1:
                break
        return best, bestxy

    def _vision_tick(self):
        # 在后轴局部坐标系中计算前瞻点，圆弧曲率为 2y / (x² + y²)。
        nearest = self._nearest()
        self.preview_i, self.preview = self._preview(nearest)
        dx = self.preview[0] - self.x
        dy = self.preview[1] - self.y
        lateral = dy * math.cos(self.theta) - dx * math.sin(self.theta)
        curvature = 2 * lateral / max(dx * dx + dy * dy, 1e-6)
        self.pure = math.degrees(math.atan(WHEELBASE * curvature))
        self.target = clamp(self.pure + self.rng.gauss(0, self.params.noise), -STEER_MAX, STEER_MAX)
        self.v_target = self.params.speed
        self.straight = self.track.curvature(nearest) < 0.1
        px, py = self.track.pts[nearest]
        tx, ty = self.track.tangent(nearest)
        self.lat = (self.y - py) * tx - (self.x - px) * ty
        self.sum_lat += abs(self.lat)
        self.max_lat = max(self.max_lat, abs(self.lat))
        self.n_lat += 1
        self.samples.append((self.t, self.pure, self.target, self.out, self.steer,
                             self.target - self.steer, self.lat, self.v / self.params.speed,
                             float(self.straight)))

    def _servo_tick(self, dt):
        limit = self.params.rate * dt
        self.out += clamp(self.target - self.out, -limit, limit)
        self.steer += (self.out - self.steer) * (1.0 - math.exp(-dt / self.params.tau))
        self.max_out = max(self.max_out, abs(self.out))
        self.max_steer = max(self.max_steer, abs(self.steer))

    # ---------------- 推进 ----------------
    def step(self, dt=BASE_DT):
        if self.finished:
            return
        self.t += dt
        self.base_count += 1

        a = 1.0 - math.exp(-dt / SPEED_TAU)
        self.v += (self.v_target - self.v) * a
        self.x += self.v * math.cos(self.theta) * dt
        self.y += self.v * math.sin(self.theta) * dt
        self.theta += self.v / WHEELBASE * math.tan(math.radians(self.steer)) * dt
        self.distance += self.v * dt

        self._servo_tick(dt)
        if self.base_count % VISION_EVERY == 0:
            self._vision_tick()
        if self.base_count % 4 == 0:
            self.trace.append((self.x, self.y))
            if len(self.trace) > 20000:
                self.trace.pop(0)

        # 开赛道到头：减速停车
        if not self.track.closed:
            if self.distance >= self.track.total - 0.25:
                self.v_target = 0.0
            if self.distance >= self.track.total - 0.35 and self.v < 0.05:
                self.finished = True

    def advance(self, dt_real):
        """把真实时间切成 BASE_DT 步；最多补 0.05s，避免卡顿后追帧。"""
        self._acc = getattr(self, "_acc", 0.0) + min(dt_real, 0.05)
        n = 0
        while self._acc >= BASE_DT and n < 40:
            self.step()
            self._acc -= BASE_DT
            n += 1
        return n


def run_headless(track, params, seconds=15.0):
    sim = Sim(track, params)
    for _ in range(int(seconds / BASE_DT)):
        sim.step()
        if sim.finished:
            break
    return sim


# ---------------- 自检 ----------------
def selftest():
    ok = True
    print(f"{'赛道':<8} {'平均横偏':>9} {'最大横偏':>9} {'最大舵角':>9} "
          f"{'最大下发':>9} {'里程':>7} {'用时':>6}")
    for name in TRACK_NAMES:
        tr = build_track(name)
        sim = run_headless(tr, Params(), 15.0)
        avg = sim.sum_lat / max(1, sim.n_lat)
        dur = sim.t
        finite = all(math.isfinite(v) for v in
                     (sim.x, sim.y, sim.theta, sim.v, sim.out, sim.steer, sim.pure, sim.target))
        bad = []
        if not finite:
            bad.append("NaN")
        if not (0.0 <= sim.v <= Params().speed * 1.05 + 0.01):
            bad.append(f"v={sim.v:.2f}")
        if sim.max_out > STEER_MAX + 0.01 or sim.max_steer > STEER_MAX + 0.01:
            bad.append("舵角越界")
        if sim.distance < 1.0:
            bad.append("没动")
        if sim.max_lat > 0.9:
            bad.append(f"横偏{sim.max_lat:.2f}")
        if any(not all(math.isfinite(x) for x in s) for s in sim.samples):
            bad.append("采样NaN")
        ok = ok and not bad
        print(f"{name:<8} {avg:9.3f} {sim.max_lat:9.3f} {sim.max_steer:9.1f} "
              f"{sim.max_out:9.1f} {sim.distance:7.2f} {dur:6.2f}"
              + (f"  FAIL: {', '.join(bad)}" if bad else "  ok"))
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(selftest())
