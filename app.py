"""智能车调参模拟器 —— tkinter 界面（零依赖，双击 run.bat 打开）。

左侧参数实时生效；右上画赛道与轨迹，右下看实时曲线和参数扫描。
"""
from __future__ import annotations

import math
import time
import tkinter as tk
from dataclasses import replace
from tkinter import ttk

import sim_core as sc

# ---- 深色配色（dataviz 校验：surface #1a1a19 上 PASS）----
PAGE = "#0d0d0d"
SURF = "#1a1a19"
INK = "#ffffff"
INK2 = "#c3c2b7"
MUTED = "#898781"
GRID = "#2c2c2a"
AXIS = "#383835"
BLUE = "#3987e5"
ORANGE = "#d95926"
AQUA = "#199e70"
YELLOW = "#c98500"
VIOLET = "#9085e9"
MAGENTA = "#d55181"

FONT = ("Microsoft YaHei UI", 9)
FONT_S = ("Microsoft YaHei UI", 8)
FONT_MONO = ("Consolas", 9)

WIN = 10.0  # 曲线滚动窗 s

GROUPS = [
    ("路径跟踪", [
        ("Ld", "前瞻距离", 0.35, 1.6, 0.01, 2, "m"),
        ("speed", "目标速度", 0.5, 3.0, 0.05, 2, "m/s"),
    ]),
    ("转向响应", [
        ("tau_ms", "响应时间", 15, 300, 5, 0, "ms"),
        ("rate", "转速上限", 40, 500, 10, 0, "°/s"),
        ("noise", "测量噪声", 0.0, 6.0, 0.1, 1, "°"),
    ]),
]

# 曲线面板：(标题, [(取值, 颜色, 名称)], 固定值域或 None=自适应, 小数位)
G = {
    "target": lambda s: s[2],
    "out":    lambda s: s[3],
    "steer":  lambda s: s[4],
    "err":    lambda s: s[2] - s[3],
    "lat":    lambda s: s[6],
    "sf":     lambda s: s[7],
}
PANELS = [
    ("舵角：目标 / 下发 / 实际",
     [("target", BLUE, "目标"), ("out", ORANGE, "下发"), ("steer", AQUA, "实际")],
     (-35.0, 35.0), 0),
    ("限速误差 target−out", [("err", YELLOW, "误差")], None, 0),
    ("横向误差", [("lat", VIOLET, "横偏")], None, 2),
    ("速度系数 v / 目标", [("sf", MAGENTA, "速度")], (0.0, 1.3), 1),
]

# 扫描参数：(属性, 显示名)
SWEEP = [("Ld", "前瞻距离"), ("speed", "目标速度"), ("rate", "转速上限"), ("noise", "测量噪声")]

_CANDS = {
    0: [5, 10, 15, 20, 30, 45, 60, 90, 120],
    1: [0.2, 0.5, 1, 2, 3, 5, 8, 12, 20],
    2: [0.02, 0.05, 0.1, 0.2, 0.3, 0.5, 1, 2],
}


def _nice(m, dig):
    for c in _CANDS[dig]:
        if c >= m * 1.05:
            return c
    return _CANDS[dig][-1]


class ParamRow(tk.Frame):
    def __init__(self, master, app, attr, name, lo, hi, res, dig, unit):
        super().__init__(master, bg=PAGE)
        self.app, self.attr = app, attr
        self._lo, self._hi, self._dig = lo, hi, dig
        v = app.read_param(attr)
        self.var = tk.StringVar(value=self._fmt(v))
        tk.Label(self, text=name, width=9, anchor="e", bg=PAGE, fg=INK2,
                 font=FONT).pack(side="left")
        self.scale = tk.Scale(self, from_=lo, to=hi, resolution=res,
                              orient="horizontal", showvalue=False, length=150,
                              width=9, sliderlength=12, bg=PAGE, fg=INK2,
                              troughcolor=SURF, highlightthickness=0, bd=0,
                              sliderrelief="flat", command=self._on_scale)
        self.scale.set(v)
        self.scale.pack(side="left", fill="x", expand=True, padx=4)
        tk.Entry(self, textvariable=self.var, width=6, justify="right",
                 bg=SURF, fg=INK, insertbackground=INK, relief="flat",
                 font=FONT_MONO).pack(side="left")
        tk.Label(self, text=unit, width=3, anchor="w", bg=PAGE, fg=MUTED,
                 font=FONT_S).pack(side="left")
        for seq in ("<Return>", "<FocusOut>"):
            self.winfo_children()[-2].bind(seq, self._on_entry)

    def _fmt(self, v):
        return f"{v:.{self._dig}f}"

    def _on_scale(self, text):
        v = float(text)
        self.var.set(self._fmt(v))
        self.app.write_param(self.attr, v)

    def _on_entry(self, _=None):
        try:
            v = float(self.var.get())
        except ValueError:
            v = self.scale.get()
        v = min(max(v, self._lo), self._hi)
        self.scale.set(v)
        self.var.set(self._fmt(v))
        self.app.write_param(self.attr, v)

    def set_value(self, v):
        self.scale.set(v)
        self.var.set(self._fmt(v))
        self.app.write_param(self.attr, v)


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("智能车调参模拟器")
        self.geometry("1360x860")
        self.minsize(1040, 680)
        self.configure(bg=PAGE)

        self.params = sc.Params()
        self.track = sc.build_track(sc.TRACK_NAMES[0])
        self.track_i = 0
        self.sim = sc.Sim(self.track, self.params)
        self.baseline = None
        self.running = True
        self.paused = False
        self.sweep_rows = []
        self.sweep_label = ""
        self.last_wall = time.perf_counter()
        self.frame = 0

        self._style()
        self._build_ui()
        self.after(16, self._tick)

    # ---------------- 参数桥 ----------------
    def read_param(self, attr):
        if attr == "tau_ms":
            return self.params.tau * 1000.0
        return getattr(self.params, attr)

    def write_param(self, attr, v):
        if attr == "tau_ms":
            self.params.tau = v / 1000.0
        else:
            setattr(self.params, attr, v)

    # ---------------- 界面 ----------------
    def _style(self):
        st = ttk.Style(self)
        st.theme_use("clam")
        st.configure("TNotebook", background=PAGE, borderwidth=0)
        st.configure("TNotebook.Tab", background=SURF, foreground=INK2,
                     padding=(12, 4))
        st.map("TNotebook.Tab", background=[("selected", AXIS)],
               foreground=[("selected", INK)])
        st.configure("TCombobox", fieldbackground=SURF, background=SURF,
                     foreground=INK, arrowcolor=INK2)
        st.map("TCombobox", fieldbackground=[("readonly", SURF)])

    def _btn(self, parent, text, cmd, primary=False):
        return tk.Button(parent, text=text, command=cmd,
                         bg=BLUE if primary else SURF, fg=INK,
                         activebackground=AXIS, activeforeground=INK,
                         relief="flat", bd=0, padx=10, pady=4,
                         font=FONT, cursor="hand2")

    def _build_ui(self):
        self.rowconfigure(0, weight=1)
        self.columnconfigure(1, weight=1)

        left = tk.Frame(self, bg=PAGE)
        left.grid(row=0, column=0, sticky="ns", padx=(12, 4), pady=(10, 0))
        tk.Label(left, text="参数（实时生效）", bg=PAGE, fg=INK,
                 font=("Microsoft YaHei UI", 10, "bold"),
                 anchor="w").pack(fill="x")
        self.rows = {}
        for header, specs in GROUPS:
            tk.Label(left, text=header, bg=PAGE, fg=MUTED, anchor="w",
                     font=("Microsoft YaHei UI", 8, "bold")).pack(
                fill="x", pady=(6, 0))
            for spec in specs:
                row = ParamRow(left, self, *spec)
                row.pack(fill="x")
                self.rows[spec[0]] = row
        tk.Label(left, text="先设基线，再调整前瞻距离并重置。灰线显示基线轨迹，蓝线显示当前轨迹。",
                 bg=PAGE, fg=MUTED, font=FONT, justify="left", wraplength=300).pack(pady=10)

        bt = tk.Frame(left, bg=PAGE)
        bt.pack(fill="x", pady=(6, 0))
        for col in (0, 1):
            bt.columnconfigure(col, weight=1)
        self.pause_btn = self._btn(bt, "暂停", self.toggle_pause)
        self._btn(bt, "出发 / 重置", self.restart, primary=True).grid(
            row=0, column=0, sticky="we", padx=(0, 3), pady=2)
        self.pause_btn.grid(row=0, column=1, sticky="we", padx=(3, 0), pady=2)
        self._btn(bt, "换赛道", self.next_track).grid(
            row=1, column=0, sticky="we", padx=(0, 3), pady=2)
        self._btn(bt, "设为基线", self.set_baseline).grid(
            row=1, column=1, sticky="we", padx=(3, 0), pady=2)
        self._btn(bt, "导出参数", self.export).grid(
            row=2, column=0, columnspan=2, sticky="we", pady=2)

        self.base_var = tk.StringVar(value="基线：无")
        tk.Label(left, textvariable=self.base_var, bg=PAGE, fg=MUTED,
                 font=FONT_S, anchor="w", justify="left",
                 wraplength=320).pack(fill="x", pady=(8, 0))

        right = tk.Frame(self, bg=PAGE)
        right.grid(row=0, column=1, sticky="nsew", padx=(4, 12), pady=(10, 0))

        self.map = tk.Canvas(right, bg=SURF, highlightthickness=0)
        self.map.pack(fill="both", expand=True)
        self.map.bind("<Configure>", lambda e: self.draw_map())

        self.nb = ttk.Notebook(right)
        self.nb.pack(fill="x", pady=(6, 0))
        tab1 = tk.Frame(self.nb, bg=SURF, height=320)
        tab2 = tk.Frame(self.nb, bg=SURF, height=320)
        tab1.pack_propagate(False)
        tab2.pack_propagate(False)
        self.nb.add(tab1, text="实时曲线")
        self.nb.add(tab2, text="参数扫描")

        self.chart = tk.Canvas(tab1, bg=SURF, highlightthickness=0)
        self.chart.pack(fill="both", expand=True)
        self.chart.bind("<Configure>", lambda e: self.draw_charts())

        ctrl = tk.Frame(tab2, bg=SURF)
        ctrl.pack(fill="x", padx=8, pady=6)
        tk.Label(ctrl, text="参数", bg=SURF, fg=INK2, font=FONT).pack(side="left")
        self.sweep_key = tk.StringVar(value=SWEEP[0][1])
        cb = ttk.Combobox(ctrl, textvariable=self.sweep_key, width=10,
                          state="readonly", values=[s[1] for s in SWEEP])
        cb.pack(side="left", padx=4)
        cb.bind("<<ComboboxSelected>>", self._sweep_defaults)
        for label, var, width in (("起", None, 6), ("止", None, 6), ("点", None, 3)):
            tk.Label(ctrl, text=label, bg=SURF, fg=INK2, font=FONT).pack(
                side="left", padx=(6, 2))
            sv = tk.StringVar()
            tk.Entry(ctrl, textvariable=sv, width=width, justify="right",
                     bg=PAGE, fg=INK, insertbackground=INK, relief="flat",
                     font=FONT_MONO).pack(side="left")
            if var is None:
                setattr(self, f"sweep_{'lo' if label == '起' else 'hi' if label == '止' else 'n'}", sv)
        self.sweep_n.set("7")
        self._btn(ctrl, "开始扫描", self.run_sweep, primary=True).pack(
            side="left", padx=(10, 4))
        self.sweep_hint = tk.Label(ctrl, text="", bg=SURF, fg=MUTED, font=FONT_S)
        self.sweep_hint.pack(side="left", padx=4)

        self.sweep_canvas = tk.Canvas(tab2, bg=SURF, highlightthickness=0)
        self.sweep_canvas.pack(fill="both", expand=True, padx=4, pady=(0, 4))
        self.sweep_canvas.bind("<Configure>", lambda e: self.draw_sweep())
        self._sweep_defaults()

        self.status = tk.StringVar(value="就绪")
        tk.Label(self, textvariable=self.status, bg=PAGE, fg=INK2,
                 anchor="w", font=FONT).grid(row=1, column=0, columnspan=2,
                                             sticky="we", padx=12)
        tk.Label(self, text="简化模型：不是 C++ 原样运行，τ 与 aim→m/s 未标定，"
                           "看趋势别信绝对值；直道滤波 α 越小越平滑。"
                           "｜轨迹蓝 · 后轴橙 · 预瞄青 · 起点黄 · 基线灰",
                 bg=PAGE, fg=MUTED, anchor="w", font=FONT_S).grid(
            row=2, column=0, columnspan=2, sticky="we", padx=12, pady=(0, 8))

    # ---------------- 动作 ----------------
    def restart(self):
        self.sim = sc.Sim(self.track, self.params)
        self.running = True
        self.paused = False
        self.pause_btn.configure(text="暂停")

    def toggle_pause(self):
        self.paused = not self.paused
        self.pause_btn.configure(text="继续" if self.paused else "暂停")

    def next_track(self):
        self.track_i = (self.track_i + 1) % len(sc.TRACK_NAMES)
        self.track = sc.build_track(sc.TRACK_NAMES[self.track_i])
        self.baseline = None
        self.base_var.set("基线：无（换赛道已清空）")
        self.restart()

    def set_baseline(self):
        sim = sc.run_headless(sc.build_track(self.track.name),
                              replace(self.params), 15.0)
        self.baseline = {"samples": list(sim.samples), "trace": list(sim.trace)}
        p = self.params
        self.base_var.set(f"基线：{self.track.name}  Ld={p.Ld:.2f} m  v={p.speed:.2f} m/s")

    def export(self):
        import json
        txt = json.dumps(vars(self.params), indent=2)
        top = tk.Toplevel(self)
        top.title("导出参数")
        top.configure(bg=PAGE)
        t = tk.Text(top, bg=SURF, fg=INK, insertbackground=INK, relief="flat",
                    font=FONT_MONO, width=72, height=10)
        t.insert("1.0", txt)
        t.configure(state="disabled")
        t.pack(padx=10, pady=10, fill="both", expand=True)

        def copy():
            self.clipboard_clear()
            self.clipboard_append(txt)

        self._btn(top, "复制到剪贴板", copy, primary=True).pack(pady=(0, 10))

    # ---------------- 扫描 ----------------
    def _sweep_defaults(self, _=None):
        name = self.sweep_key.get()
        ranges = [(0.4, 1.4), (0.7, 2.5), (60, 360), (0, 5)]
        lo, hi = dict(zip([item[1] for item in SWEEP], ranges))[name]
        self.sweep_lo.set(str(lo))
        self.sweep_hi.set(str(hi))

    def run_sweep(self):
        try:
            key, name = next((s for s in SWEEP if s[1] == self.sweep_key.get()))
            lo = float(self.sweep_lo.get())
            hi = float(self.sweep_hi.get())
            n = int(float(self.sweep_n.get()))
        except (StopIteration, ValueError, OverflowError):
            self.sweep_hint.configure(text="输入不合法")
            return
        if not (math.isfinite(lo) and math.isfinite(hi)) or min(lo, hi) < 0 or (key != "noise" and min(lo, hi) <= 0) or max(lo, hi) > {"Ld": 3, "noise": 30, "speed": 10, "rate": 1000}[key]:
            self.sweep_hint.configure(text="请使用合理的正数范围")
            return
        n = max(3, min(15, n))
        if hi == lo:
            hi = lo + 0.1
        if hi < lo:
            lo, hi = hi, lo
        self.sweep_hint.configure(text="扫描中…")
        self.update_idletasks()
        was = self.paused
        self.paused = True
        base = replace(self.params)
        track = sc.build_track(self.track.name)
        rows = []
        for i in range(n):
            v = lo + (hi - lo) * i / (n - 1)
            p = replace(base)
            setattr(p, key, v)
            sim = sc.run_headless(track, p, 12.0)
            rows.append((v, sim.sum_lat / max(1, sim.n_lat), sim.max_lat))
        self.sweep_rows = rows
        self.sweep_label = name
        self.paused = was
        self.sweep_hint.configure(text=f"完成：{n} 点 × 12s")
        self.draw_sweep()

    # ---------------- 绘制：赛道 ----------------
    def draw_map(self):
        c = self.map
        w, h = c.winfo_width(), c.winfo_height()
        if w < 40 or h < 40:
            return
        c.delete("all")
        tr = self.track
        xs = [p[0] for p in tr.pts]
        ys = [p[1] for p in tr.pts]
        pad = 0.45
        minx, maxx = min(xs) - pad, max(xs) + pad
        miny, maxy = min(ys) - pad, max(ys) + pad
        s = min((w - 24) / (maxx - minx), (h - 24) / (maxy - miny))
        cx, cy = (minx + maxx) / 2, (miny + maxy) / 2

        def m(x, y):
            return w / 2 + (x - cx) * s, h / 2 - (y - cy) * s

        def poly(pts, closed_):
            co = []
            for x, y in pts:
                px, py = m(x, y)
                co += [px, py]
            if closed_ and co:
                co += co[:2]
            return co

        half = 0.5 * sc.LANE_WIDTH
        left, right = [], []
        for i, (x, y) in enumerate(tr.pts):
            tx, ty = tr.tangent(i)
            left.append((x - half * ty, y + half * tx))
            right.append((x + half * ty, y - half * tx))
        c.create_line(*poly(left, tr.closed), fill=AXIS, width=1)
        c.create_line(*poly(right, tr.closed), fill=AXIS, width=1)
        c.create_line(*poly(tr.pts, tr.closed), fill=GRID, width=1, dash=(4, 4))

        sx, sy = m(*tr.start)
        c.create_oval(sx - 4, sy - 4, sx + 4, sy + 4, outline=YELLOW, width=2)

        if self.baseline and self.baseline["trace"]:
            gtr = self.baseline["trace"]
            step = max(1, len(gtr) // 1200)
            c.create_line(*poly(gtr[::step], False), fill=MUTED, width=1)

        trc = self.sim.trace
        if len(trc) >= 2:
            step = max(1, len(trc) // 1200)
            c.create_line(*poly(trc[::step], False), fill=BLUE, width=2)

        s_ = self.sim
        px, py = m(*s_.preview)
        c.create_line(px - 5, py, px + 5, py, fill=AQUA, width=2)
        c.create_line(px, py - 5, px, py + 5, fill=AQUA, width=2)

        th = s_.theta
        cos_t, sin_t = math.cos(th), math.sin(th)
        cxw = s_.x + 0.12 * cos_t
        cyw = s_.y + 0.12 * sin_t
        body = []
        for dx, dy in ((0.15, 0.09), (0.15, -0.09), (-0.15, -0.09), (-0.15, 0.09)):
            body.append((cxw + dx * cos_t - dy * sin_t,
                         cyw + dx * sin_t + dy * cos_t))
        c.create_polygon(*poly(body, True), fill=AXIS, outline=INK, width=2)
        a = m(s_.x, s_.y)
        b = m(s_.x + 0.28 * cos_t, s_.y + 0.28 * sin_t)
        c.create_line(a[0], a[1], b[0], b[1], fill=BLUE, width=2)
        c.create_oval(a[0] - 3, a[1] - 3, a[0] + 3, a[1] + 3,
                      fill=ORANGE, outline="")

    # ---------------- 绘制：实时曲线 ----------------
    def draw_charts(self):
        c = self.chart
        w, h = c.winfo_width(), c.winfo_height()
        if w < 120 or h < 80:
            return
        c.delete("all")
        L, R = 56, w - 16
        t_end = self.sim.t
        data = [s for s in self.sim.samples if s[0] >= t_end - WIN]
        bdata, bt = [], 0.0
        if self.baseline and self.baseline["samples"]:
            bs = self.baseline["samples"]
            bt = bs[-1][0]
            bdata = [s for s in bs if s[0] >= bt - WIN]

        ph = (h - 4) / 4.0

        def xm(t):
            return L + (t - (t_end - WIN)) / WIN * (R - L)

        for k, (title, series, rng, dig) in enumerate(PANELS):
            top = 4 + k * ph
            y0, y1 = top + 16, top + ph - 16
            c.create_text(L, top + 4, text=title, anchor="w",
                          fill=INK2, font=FONT_S)
            if rng is not None:
                lo, hi = rng
            else:
                m_ = 0.0
                for s in data:
                    m_ = max(m_, abs(G[series[0][0]](s)))
                for s in bdata:
                    m_ = max(m_, abs(G[series[0][0]](s)))
                m_ = _nice(m_, dig)
                lo, hi = -m_, m_

            def ym(v, y0=y0, y1=y1, lo=lo, hi=hi):
                return y1 - (v - lo) / (hi - lo) * (y1 - y0)

            for f in (0.0, 0.5, 1.0):
                v = lo + (hi - lo) * f
                yy = ym(v)
                c.create_line(L, yy, R, yy, fill=GRID)
                c.create_text(L - 4, yy, text=f"{v:.{dig}f}", anchor="e",
                              fill=MUTED, font=FONT_S)
            if lo < 0 < hi:
                c.create_line(L, ym(0), R, ym(0), fill=AXIS)

            for i in range(5):
                f = i / 4.0
                xx = L + f * (R - L)
                c.create_line(xx, top + 16, xx, y1, fill=GRID)
                if k == 3:
                    c.create_text(xx, h - 6, text="现在" if f == 1 else
                                  f"{int(f * WIN - WIN)}s", fill=MUTED,
                                  font=FONT_S)

            if bdata:
                step = max(1, len(bdata) // 420)
                for key, _color, _name in series:
                    pts = []
                    for s in bdata[::step]:
                        pts += [xm(t_end - (bt - s[0])), ym(G[key](s))]
                    if len(pts) >= 4:
                        c.create_line(*pts, fill=MUTED, width=1)

            step = max(1, len(data) // 420)
            for key, color, _name in series:
                pts = []
                for s in data[::step]:
                    pts += [xm(s[0]), ym(G[key](s))]
                if len(pts) >= 4:
                    c.create_line(*pts, fill=color, width=2)

            if len(series) > 1:
                lx = R - 68 * len(series)
                for _key, color, name in series:
                    c.create_line(lx, top + 7, lx + 14, top + 7,
                                  fill=color, width=2)
                    c.create_text(lx + 18, top + 7, text=name, anchor="w",
                                  fill=INK2, font=FONT_S)
                    lx += 68

    # ---------------- 绘制：参数扫描 ----------------
    def draw_sweep(self):
        c = self.sweep_canvas
        w, h = c.winfo_width(), c.winfo_height()
        if w < 80 or h < 60:
            return
        c.delete("all")
        rows = self.sweep_rows
        if not rows:
            c.create_text(w / 2, h / 2,
                          text="选参数和范围 → 开始扫描（每条 headless 跑 12s）",
                          fill=MUTED, font=FONT)
            return
        L, R, T, B = 62, w - 40, 26, h - 36
        c.create_text(L, 8, text=f"扫描：{self.sweep_label}（横轴=参数值，纵轴=横向误差 m）",
                      anchor="w", fill=INK2, font=FONT_S)
        vmin = min(r[0] for r in rows)
        vmax = max(r[0] for r in rows)
        ymax = _nice(max(max(r[1], r[2]) for r in rows), 2)

        def X(v):
            return L + (v - vmin) / (vmax - vmin or 1) * (R - L)

        def Y(e):
            return B - e / ymax * (B - T)

        for f in (0.0, 0.5, 1.0):
            v = ymax * f
            yy = Y(v)
            c.create_line(L, yy, R, yy, fill=GRID)
            c.create_text(L - 4, yy, text=f"{v:.2f}", anchor="e",
                          fill=MUTED, font=FONT_S)
        for r in rows:
            xx = X(r[0])
            c.create_line(xx, T, xx, B, fill=GRID)
            c.create_text(xx, B + 6, text=f"{r[0]:.2f}" if vmax - vmin < 5
                          else f"{r[0]:.1f}", angle=30, anchor="ne",
                          fill=MUTED, font=FONT_S)

        for idx, color in ((1, BLUE), (2, ORANGE)):
            pts = []
            for r in rows:
                pts += [X(r[0]), Y(r[idx])]
            c.create_line(*pts, fill=color, width=2)
            for r in rows:
                xx, yy = X(r[0]), Y(r[idx])
                c.create_oval(xx - 3, yy - 3, xx + 3, yy + 3,
                              fill=color, outline=SURF, width=2)

        lx = R - 160
        for color, name in ((BLUE, "平均横偏"), (ORANGE, "最大横偏")):
            c.create_line(lx, 12, lx + 14, 12, fill=color, width=2)
            c.create_text(lx + 18, 12, text=name, anchor="w",
                          fill=INK2, font=FONT_S)
            lx += 80

    # ---------------- 主循环 ----------------
    def _tick(self):
        now = time.perf_counter()
        dt = now - self.last_wall
        self.last_wall = now
        if self.running and not self.paused and not self.sim.finished:
            self.sim.advance(dt)
            if self.sim.finished:
                self.running = False
        self.frame += 1
        if self.frame % 2 == 0:
            self.draw_map()
        if self.frame % 6 == 0:
            self.draw_charts()
        self.update_status()
        self.after(16, self._tick)

    def update_status(self):
        s = self.sim
        kind = "直道" if s.straight else "弯道"
        st = "到达终点（点 出发/重置 再跑）" if s.finished else (
            "暂停" if self.paused else "运行")
        avg = s.sum_lat / max(1, s.n_lat)
        self.status.set(
            f"{st} ｜ {self.track.name} ｜ t={s.t:5.1f}s  v={s.v:.2f} m/s  "
            f"pure={s.pure:+5.1f}°  {kind} ｜ 横偏 平均 {avg:.3f} m "
            f"最大 {s.max_lat:.3f} m")


def main():
    App().mainloop()


if __name__ == "__main__":
    main()
