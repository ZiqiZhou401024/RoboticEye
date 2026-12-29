# -*- coding: utf-8 -*-
"""
超声波V1 眼动逻辑仿真器
============================================================
用途：在电脑上仿真 Arduino《超声波V1.ino》的动作逻辑，不用反复烧录。
     逻辑、参数、时序与 .ino 完全一致，可用来验证：
       - 待机时手一进入(40cm内) → 立即启动 D 功能（不用等离开、不看停留时长）
       - D 功能：眼球扫动 + 眼睑眨眼，每眨一次停 3 秒，共 100 轮
       - 运行中手进入并长按 ≥1 秒 → 停止并回中（关闭）
       - 动作后 1 秒冷却期防边界抖动误触发
     注意：原"按时长判定(10ms~3s)"已废弃——真实操作中手停留常>3s或
           一直不离开，导致无法启动；改为"进入即启动"后彻底消除该问题。

运行：python 超声波V1_仿真.py
命令行自测：python 超声波V1_仿真.py --selftest
依赖：仅 Python 标准库 tkinter（Python 3 自带，无需 pip 安装）
============================================================
"""

try:
    import tkinter as tk
    from tkinter import ttk
    TK_OK = True
except ImportError:
    TK_OK = False  # 无图形库时仍可用命令行自测

# ==================== 与 Arduino 完全一致的参数 ====================
PAUSE = 400               # 眼球到位后的停顿 ms
ROUND_HOLD_MS = 3000      # 每次眨眼后睁眼保持 3 秒
CLOSE_HOLD_MS = 600
LID_OPEN_ANGLE = 120
LID_CLOSE_ANGLE = 0
LID_STEP_MS = 5           # 每 5ms 走 1°
MAX_ROUND = 100           # D 功能自动演示轮数

ACTION_COOLDOWN_MS = 1000   # 动作后 1 秒冷却期，防边界抖动误关
CLOSE_TOUCH_MIN_MS = 1000   # 运行中长按 ≥1 秒 → 关闭

# 状态常量（与 .ino 一一对应；4 原为 B 的 UPDOWN，已取消）
IDLE, BLINK_OPEN, BLINK_CLOSE, CLOSED_HOLD = 0, 1, 2, 3
LOOK_LEFT, WAIT_L, BACK_CENTER1, BLINK1 = 5, 6, 7, 8
LOOK_RIGHT, WAIT_R, BACK_CENTER2, BLINK2 = 9, 10, 11, 12
SCAN_L, WAIT_SL, SCAN_R, WAIT_SR = 13, 14, 15, 16
BACK_CENTER3, BLINK3, ROUND_HOLD, HOLD1, HOLD2 = 17, 18, 19, 20, 21

STAGE_NAMES = {
    IDLE: "待机 IDLE",
    LOOK_LEFT: "D-左扫", WAIT_L: "D-左停", BACK_CENTER1: "D-回中1", BLINK1: "D-眨眼1", HOLD1: "D-停3秒(1)",
    LOOK_RIGHT: "D-右扫", WAIT_R: "D-右停", BACK_CENTER2: "D-回中2", BLINK2: "D-眨眼2", HOLD2: "D-停3秒(2)",
    SCAN_L: "D-再左扫", WAIT_SL: "D-左停2", SCAN_R: "D-再右扫", WAIT_SR: "D-右停2",
    BACK_CENTER3: "D-回中3", BLINK3: "D-眨眼3", ROUND_HOLD: "D-停3秒(3)",
    BLINK_OPEN: "眨眼睁开", BLINK_CLOSE: "闭眼", CLOSED_HOLD: "闭眼保持",
}

AUTO_STAGES = {LOOK_LEFT, WAIT_L, BACK_CENTER1, BLINK1, LOOK_RIGHT, WAIT_R,
               BACK_CENTER2, BLINK2, SCAN_L, WAIT_SL, SCAN_R, WAIT_SR,
               BACK_CENTER3, BLINK3, ROUND_HOLD, HOLD1, HOLD2}


class EyeSimulator:
    """与 Arduino 状态机等价的 Python 实现。以 1ms 为一个虚拟 loop 步进。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.sim_ms = 0
        self.last_action_ms = -ACTION_COOLDOWN_MS  # 初始不在冷却期
        self.stage = IDLE
        self.stage_timer = 0
        self.smooth_tmr = 0
        self.blink_tmr = 0
        self.eye_current = 90
        self.blink_angle = LID_OPEN_ANGLE
        self.blink_dir = -1
        self.loop_count = 0
        self.lid_angle = LID_OPEN_ANGLE    # 眼睑显示角度（servo 6/11）
        # 超声波遮挡状态（与 .ino 一致）
        self.touch_active = False
        self.touch_is_start_touch = False
        self.touch_start_ms = 0

    def set_stage(self, s):
        self.stage = s
        self.stage_timer = self.sim_ms

    def eye_ball_write(self, deg):
        self.eye_current = deg

    def eyelid_write(self, deg):
        self.lid_angle = deg

    # ---------- 启动功能 ----------
    def start_d(self):
        self.loop_count = 0
        self.blink_angle = LID_OPEN_ANGLE
        self.blink_dir = -1
        self.eyelid_write(LID_OPEN_ANGLE)
        self.set_stage(LOOK_LEFT)
        self.last_action_ms = self.sim_ms
        return "手进入 → D 功能：自动演示启动"

    def stop_and_center(self):
        """关闭：停止一切并回中（与 .ino 的 stopAndCenter() 一致）。"""
        self.set_stage(IDLE)
        self.loop_count = 0
        self.smooth_tmr = 0
        self.blink_tmr = 0
        self.blink_dir = -1
        self.eye_current = 90
        self.blink_angle = LID_OPEN_ANGLE
        self.lid_angle = LID_OPEN_ANGLE
        self.last_action_ms = self.sim_ms
        return "长按1秒 → 关闭：全部停止并回中"

    # ---------- 超声波触碰（与 .ino 的 checkHold() 一致） ----------
    def check_hold(self, near):
        """near=True 表示手进入 <40cm；False 表示离开。进入瞬间即判定。"""
        if near:
            if not self.touch_active:
                self.touch_active = True
                self.touch_start_ms = self.sim_ms
                if self.sim_ms - self.last_action_ms < ACTION_COOLDOWN_MS:
                    self.touch_is_start_touch = True
                    return "冷却期内，忽略本次遮挡"
                if self.stage == IDLE:
                    self.touch_is_start_touch = True
                    return self.start_d()
                self.touch_is_start_touch = False
                return "运行中：手进入，长按1秒可关闭"
            # 手持续遮挡中：运行中长按 ≥1 秒 → 关闭
            if (not self.touch_is_start_touch and self.stage != IDLE
                    and self.sim_ms - self.touch_start_ms >= CLOSE_TOUCH_MIN_MS):
                self.touch_is_start_touch = True
                return self.stop_and_center()
            return ""
        # 手离开：只复位状态，不做任何判定
        if self.touch_active:
            self.touch_active = False
            return "手离开"
        return ""

    # ---------- 动作原语 ----------
    def smooth_eye(self, target, step=4, spd=15):
        if self.sim_ms - self.smooth_tmr < spd:
            return False
        self.smooth_tmr = self.sim_ms
        if self.eye_current < target:
            self.eye_current = min(self.eye_current + step, target)
        elif self.eye_current > target:
            self.eye_current = max(self.eye_current - step, target)
        return self.eye_current == target

    def blink_once(self):
        """D 功能眼睑眨眼：睁120→闭0→睁120 为一次，返回是否完成。"""
        if self.sim_ms - self.blink_tmr < LID_STEP_MS:
            return False
        self.blink_tmr = self.sim_ms
        self.blink_angle += self.blink_dir
        if self.blink_angle <= LID_CLOSE_ANGLE:
            self.blink_angle = LID_CLOSE_ANGLE
            self.blink_dir = 1
        elif self.blink_angle >= LID_OPEN_ANGLE:
            self.blink_angle = LID_OPEN_ANGLE
            self.blink_dir = -1
            self.eyelid_write(LID_OPEN_ANGLE)
            return True
        self.eyelid_write(self.blink_angle)
        return False

    # ---------- 状态机（与 animUpdate() 一致） ----------
    def anim_update(self):
        if self.stage == IDLE:
            return
        s = self.stage
        if s == BLINK_OPEN:
            if self.blink_once():
                self.eye_ball_write(90)
                self.set_stage(IDLE)
        elif s == BLINK_CLOSE:
            self.eyelid_write(LID_CLOSE_ANGLE)
            self.blink_dir = 1
            self.set_stage(CLOSED_HOLD)
        elif s == CLOSED_HOLD:
            if self.sim_ms - self.stage_timer >= CLOSE_HOLD_MS:
                self.blink_angle = LID_CLOSE_ANGLE
                self.blink_dir = 1
                self.set_stage(BLINK_OPEN)
        elif s == LOOK_LEFT:
            if self.smooth_eye(10):  self.set_stage(WAIT_L)
        elif s == WAIT_L:
            if self.sim_ms - self.stage_timer >= PAUSE: self.set_stage(BACK_CENTER1)
        elif s == BACK_CENTER1:
            if self.smooth_eye(90):
                self.blink_angle = LID_OPEN_ANGLE
                self.set_stage(BLINK1)
        elif s == BLINK1:
            if self.blink_once(): self.set_stage(HOLD1)
        elif s == HOLD1:
            if self.sim_ms - self.stage_timer >= ROUND_HOLD_MS: self.set_stage(LOOK_RIGHT)
        elif s == LOOK_RIGHT:
            if self.smooth_eye(170): self.set_stage(WAIT_R)
        elif s == WAIT_R:
            if self.sim_ms - self.stage_timer >= PAUSE: self.set_stage(BACK_CENTER2)
        elif s == BACK_CENTER2:
            if self.smooth_eye(90):
                self.blink_angle = LID_OPEN_ANGLE
                self.set_stage(BLINK2)
        elif s == BLINK2:
            if self.blink_once(): self.set_stage(HOLD2)
        elif s == HOLD2:
            if self.sim_ms - self.stage_timer >= ROUND_HOLD_MS: self.set_stage(SCAN_L)
        elif s == SCAN_L:
            if self.smooth_eye(10): self.set_stage(WAIT_SL)
        elif s == WAIT_SL:
            if self.sim_ms - self.stage_timer >= PAUSE: self.set_stage(BACK_CENTER3)
        elif s == SCAN_R:
            if self.smooth_eye(170): self.set_stage(WAIT_SR)
        elif s == WAIT_SR:
            if self.sim_ms - self.stage_timer >= PAUSE: self.set_stage(BACK_CENTER3)
        elif s == BACK_CENTER3:
            if self.smooth_eye(90):
                self.blink_angle = LID_OPEN_ANGLE
                self.set_stage(BLINK3)
        elif s == BLINK3:
            if self.blink_once():
                self.loop_count += 1
                self.eyelid_write(LID_OPEN_ANGLE)
                if self.loop_count >= MAX_ROUND:
                    self.set_stage(IDLE)
                else:
                    self.set_stage(ROUND_HOLD)
        elif s == ROUND_HOLD:
            if self.sim_ms - self.stage_timer >= ROUND_HOLD_MS: self.set_stage(LOOK_LEFT)
        else:
            self.set_stage(IDLE)

    def step(self, loops=1):
        """推进 n 个虚拟 loop（每个 1ms），模拟 Arduino 的 loop()。"""
        for _ in range(loops):
            self.anim_update()
            self.sim_ms += 1


# ==================== 图形界面 ====================
class App:
    def __init__(self, root):
        self.root = root
        self.root.title("超声波V1 眼动逻辑仿真器（进入即启动D）")
        self.root.geometry("760x520")
        self.sim = EyeSimulator()
        self.speed = tk.IntVar(value=10)
        self.running = True
        self.realtime_holding = False

        main = ttk.Frame(root, padding=10)
        main.pack(fill="both", expand=True)

        # 左侧：眼睛画布
        left = ttk.Frame(main)
        left.pack(side="left", fill="both", expand=True)
        self.canvas = tk.Canvas(left, width=380, height=300, bg="white", highlightthickness=1,
                                highlightbackground="#999")
        self.canvas.pack(pady=5)
        self.info = tk.StringVar()
        ttk.Label(left, textvariable=self.info, font=("Consolas", 11), anchor="w",
                  justify="left").pack(fill="x", pady=5)

        # 右侧：控制面板
        right = ttk.LabelFrame(main, text="模拟超声波触碰", padding=10)
        right.pack(side="right", fill="y", padx=(10, 0))

        for ms, label in [(50, "碰一下(50ms) → D"), (500, "碰500ms → D"),
                          (2000, "碰2秒 → D"), (6000, "碰6秒 → D"),
                          (10000, "碰10秒 → D")]:
            ttk.Button(right, text=label, width=20,
                       command=lambda m=ms: self.do_touch(m)).pack(pady=2)

        ttk.Separator(right).pack(fill="x", pady=8)
        ttk.Label(right, text="实时按住测试：").pack()
        self.hold_btn = tk.Button(right, text="按住=手在超声波前", width=20)
        self.hold_btn.pack(pady=2)
        self.hold_btn.bind("<ButtonPress-1>", self.on_press)
        self.hold_btn.bind("<ButtonRelease-1>", self.on_release)
        self.hold_live = tk.StringVar(value="")
        ttk.Label(right, textvariable=self.hold_live).pack()

        ttk.Separator(right).pack(fill="x", pady=8)
        ttk.Label(right, text="仿真速度：").pack()
        for sp in (1, 5, 10, 20, 50):
            ttk.Radiobutton(right, text="%dx" % sp, variable=self.speed,
                            value=sp).pack(anchor="w")

        ttk.Separator(right).pack(fill="x", pady=8)
        ttk.Label(right, text="提示：手一靠近(40cm内)立即启动D；运行中长按1秒再松开=关闭",
                  foreground="#a00", wraplength=180).pack()
        ttk.Button(right, text="复位并停止", command=self.sim.reset).pack(pady=2)

        # 底部日志
        logframe = ttk.LabelFrame(main, text="事件日志", padding=5)
        logframe.pack(side="bottom", fill="x", pady=(8, 0))
        self.log = tk.Text(logframe, height=5, width=90)
        self.log.pack(fill="x")
        self.log.insert("end", "仿真器就绪。点击右侧按钮或按住实时按钮开始。\n")

        self.tick()

    def print_log(self, text):
        self.log.insert("end", text + "\n")
        self.log.see("end")

    def do_touch(self, ms):
        """模拟一次完整触碰：进入 → 停留 ms → 离开。"""
        msg1 = self.sim.check_hold(True)
        self.sim.step(ms)
        msg2 = self.sim.check_hold(False)
        self.print_log("碰 %d ms → %s %s" % (ms, msg1, msg2))

    def on_press(self, event):
        self.realtime_holding = True
        msg = self.sim.check_hold(True)
        self.hold_live.set("手在超声波前，计时中...")
        self.print_log("手进入 → %s" % msg)

    def on_release(self, event):
        self.realtime_holding = False
        msg = self.sim.check_hold(False)
        self.hold_live.set("手离开")
        self.print_log("手离开 → %s" % msg)

    def draw_eye(self):
        c = self.canvas
        c.delete("all")
        cx, cy = 190, 150
        # 眼白
        c.create_oval(cx - 130, cy - 80, cx + 130, cy + 80, fill="white", outline="#444", width=2)
        # 瞳孔水平位置：eyeCurrent 10~170 → 偏移 -70~+70
        px = cx + (self.sim.eye_current - 90) * 0.85
        c.create_oval(px - 34, cy - 34, px + 34, cy + 34, fill="#3a6ea5", outline="#244")
        c.create_oval(px - 12, cy - 12, px + 12, cy + 12, fill="#111")
        # 眼睑覆盖：120°=全开，0°=全闭
        lid = max(0, min(LID_OPEN_ANGLE, self.sim.lid_angle))
        cover = (LID_OPEN_ANGLE - lid) / LID_OPEN_ANGLE * 165
        c.create_rectangle(cx - 132, cy - 82, cx + 132, cy - 82 + cover,
                           fill="#d9a066", outline="")
        # 眼睑角度条（servo 6/11）
        c.create_text(30, 22, text="眼睑(6/11):", anchor="w", fill="#333")
        c.create_rectangle(110, 14, 310, 28, outline="#888")
        c.create_rectangle(110, 14, 110 + 200 * max(0, min(120, self.sim.lid_angle)) / 120, 28,
                           fill="#d9a066", outline="")

    def tick(self):
        if self.running:
            self.sim.step(self.speed.get())
            if self.realtime_holding:
                # 手持续在超声波前：持续检测长按关闭
                msg = self.sim.check_hold(True)
                if msg and "关闭" in msg:
                    self.print_log(msg)
        s = self.sim
        self.info.set(
            "仿真时间: %.1fs   状态: %s\n"
            "轮数: %d / %d   眼球角度: %d°\n"
            "眼睑角度: %d°"
            % (s.sim_ms / 1000.0, STAGE_NAMES.get(s.stage, str(s.stage)),
               s.loop_count, MAX_ROUND, s.eye_current,
               s.lid_angle))
        self.draw_eye()
        self.root.after(20, self.tick)


def selftest():
    """命令行自测：验证进入即启动、D 状态机、长按关闭，无需图形库。"""
    print("=== 进入即启动：手一靠近就启动D（停留时长不影响）===")
    for ms in [10, 50, 500, 2000, 2999, 3000, 6000, 10000]:
        s = EyeSimulator()
        msg = s.check_hold(True)
        started = (s.stage == LOOK_LEFT)   # 进入瞬间应立即启动（此时状态机尚未推进）
        s.step(ms)
        s.check_hold(False)
        print("  碰 %5dms -> %s  %s  (%s)"
              % (ms, "D" if started else "-", "OK" if started else "FAIL", msg))

    print("=== D 功能推进 13 秒（应完成 1 轮 = 3 次眨眼）===")
    s = EyeSimulator(); s.check_hold(True)
    seen = set()
    for _ in range(13000):
        s.step(); seen.add(s.stage)
    print("  完成轮数 =", s.loop_count)
    print("  经历眨眼:", [STAGE_NAMES[x] for x in (BLINK1, BLINK2, BLINK3) if x in seen])
    print("  经历停留:", [STAGE_NAMES[x] for x in (HOLD1, HOLD2, ROUND_HOLD) if x in seen])

    print("=== 手一直放在超声波前不离开：D 仍持续眨眼 ===")
    s = EyeSimulator(); s.check_hold(True)
    for _ in range(13000):
        s.step()
    print("  手未按离开，完成轮数 =", s.loop_count, "状态 =", STAGE_NAMES.get(s.stage))

    print("=== 启动后立刻再碰（冷却期内）应被忽略 ===")
    s = EyeSimulator(); s.check_hold(True); s.check_hold(False)
    msg = s.check_hold(True)
    print("  立刻再进入 → %s [%s]" % (msg, "OK" if "冷却期" in msg else "FAIL"))

    print("=== 运行中长按 1 秒 → 关闭回中 ===")
    s = EyeSimulator()
    s.check_hold(True)                 # 启动 D
    s.step(1200)                       # 过冷却期
    s.check_hold(False)                # 手离开
    s.check_hold(True)                 # 再次进入（运行中）
    s.step(500)                        # 长按 500ms（不够）
    mid = s.stage
    s.step(600)                        # 累计 1100ms（够）
    msg = s.check_hold(True)
    ok = (s.stage == IDLE and s.eye_current == 90 and s.lid_angle == LID_OPEN_ANGLE)
    print("  长按500ms时状态 =", STAGE_NAMES.get(mid, mid))
    print("  长按1100ms → %s [%s] 眼球=%d 眼睑=%d"
          % (msg, "OK" if ok else "FAIL", s.eye_current, s.lid_angle))


if __name__ == "__main__":
    import sys
    if "--selftest" in sys.argv or not TK_OK:
        selftest()
        if not TK_OK:
            print("\n提示：当前 Python 未安装 tkinter，已运行命令行自测。")
            print("如需图形界面，请用自带 tkinter 的 Python 3 运行本文件。")
    else:
        root = tk.Tk()
        App(root)
        root.mainloop()
