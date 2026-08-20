#!/usr/bin/env python3
"""
7qy 双超声波目标跟踪小车 — 程序流程图
全黑框白底 + 纵向流程 + 正交连线（仅水平/垂直）
主程序和中断分别绘制，下方标注名称
"""

import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Polygon

plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["Microsoft YaHei", "SimHei", "DejaVu Sans"],
    "font.size": 7.5,
    "axes.unicode_minus": False,
})

LW = 1.0

# ==================================================================
#  绘图工具函数
# ==================================================================

def Box(ax, cx, cy, w, h, txt, fs=7.5, bold=False):
    p = FancyBboxPatch((cx - w/2, cy - h/2), w, h,
                       boxstyle="round,pad=0.10",
                       fc="white", ec="black", lw=LW, zorder=3)
    ax.add_patch(p)
    lines = txt.split("\n")
    lh = fs * 0.014
    th = (len(lines) - 1) * lh
    for i, ln in enumerate(lines):
        ax.text(cx, cy + th/2 - i*lh, ln,
                ha="center", va="center", fontsize=fs,
                fontweight="bold" if bold else "normal",
                color="black", zorder=4)

def Diamond(ax, cx, cy, w, h, txt, fs=7):
    dx, dy = w/2, h/2
    poly = Polygon([(cx, cy+dy), (cx+dx, cy), (cx, cy-dy), (cx-dx, cy)],
                   fc="white", ec="black", lw=LW, zorder=3)
    ax.add_patch(poly)
    lines = txt.split("\n")
    lh = fs * 0.013
    th = (len(lines) - 1) * lh
    for i, ln in enumerate(lines):
        ax.text(cx, cy + th/2 - i*lh, ln,
                ha="center", va="center", fontsize=fs,
                color="black", zorder=4)

def Terminal(ax, cx, cy, txt, fs=8):
    w, h = 2.2, 0.48
    p = FancyBboxPatch((cx - w/2, cy - h/2), w, h,
                       boxstyle="round,pad=0.25",
                       fc="white", ec="black", lw=LW, zorder=3)
    ax.add_patch(p)
    ax.text(cx, cy, txt, ha="center", va="center", fontsize=fs,
            fontweight="bold", color="black", zorder=4)

def V(ax, x, y1, y2):
    """垂直向下箭头"""
    ax.annotate("", xy=(x, y2), xytext=(x, y1),
                arrowprops=dict(arrowstyle="->", color="black", lw=LW),
                zorder=5)

def R(ax, pts):
    """正交折线路径，末端带箭头"""
    for i in range(len(pts) - 1):
        ax.plot([pts[i][0], pts[i+1][0]],
                [pts[i][1], pts[i+1][1]],
                color="black", lw=LW, zorder=2)
    if len(pts) >= 2:
        ax.annotate("", xy=pts[-1], xytext=pts[-2],
                    arrowprops=dict(arrowstyle="->", color="black", lw=LW),
                    zorder=5)

def T(ax, x, y, txt, fs=6.5):
    """文字标注"""
    ax.text(x, y, txt, ha="center", va="center", fontsize=fs,
            color="black", zorder=6)

def add_bottom_label(ax, label_text):
    """在流程图下方添加标注"""
    ax.text(0.5, 0.01, label_text, transform=ax.transAxes,
            ha="center", va="bottom", fontsize=11, fontweight="bold",
            color="black")

# 输出到当前目录
BASE = ""

# ==================================================================
#  1. 主程序流程图
# ==================================================================

def draw_main():
    fig, ax = plt.subplots(figsize=(12, 44))
    ax.set_xlim(-6.5, 6.5)
    ax.set_ylim(-2, 56)
    ax.set_aspect("equal")
    ax.axis("off")

    BW, BH = 3.2, 0.55
    DW, DH = 2.4, 0.75
    SW, SH = 2.2, 0.48
    GAP = 0.16
    x0 = 0
    y = 55.0

    # ---------- 初始化序列 ----------
    pos = []  # (center_y, half_h)

    def s_term(txt):
        nonlocal y
        Terminal(ax, x0, y, txt)
        pos.append((y, SH/2))
        y -= SH/2 + GAP

    def s_box(txt, w=BW, h=BH, fs=7.5, bold=False):
        nonlocal y
        Box(ax, x0, y, w, h, txt, fs=fs, bold=bold)
        pos.append((y, h/2))
        y -= h/2 + GAP

    s_term("开始")
    s_box("HAL_Init()  系统初始化")
    s_box("SystemClock_Config()  72MHz")
    s_box("MX_GPIO_Init()  GPIO初始化")
    s_box("MX_TIM1_Init()  PWM电机驱动")
    s_box("MX_TIM3_Init()  输入捕获(超声波)")
    s_box("MX_USART1_UART_Init()  串口调试")
    s_box("MX_TIM4_Init()  周期定时器")
    s_box("SR04_Init(左) + SR04_Init(右)")
    s_box("HAL_TIMEx_PWMN_Start(CH1,CH2)  启动PWM")
    s_box("Motor_Stop()  PC13=LOW\nLED亮 + TB6612失能")
    s_box("TIM4_SetPeriod(50ms)  丢失搜索模式")
    s_box("HAL_TIM_Base_Start_IT(&htim4)")
    s_box("printf()  打印启动信息")

    init_last = pos[-1]  # printf 的位置

    # ---------- while(1) 入口 ----------
    y -= 0.15
    while_cy = y + BH/2
    Box(ax, x0, y, 2.8, BH, "while(1)  主循环入口", bold=True)
    y -= BH/2 + GAP

    # ---------- 读取距离 ----------
    read_cy = y + BH/2
    s_box("SR04_IsDataReady()  读取左右原始距离")
    s_box("距离消抖滤波 (5cm阈值)")
    s_box("超时保护 (100ms独立超时)")

    # ---------- 判断: 目标在2米内? ----------
    dec_cy = y + DH/2
    Diamond(ax, x0, y, DW, DH, "目标在\n2米内?")
    y -= DH/2 + 0.55

    # ========== YES 分支 (左侧) ==========
    Lx = -3.8
    Ly = y

    # 子判断: 原状态丢失?
    wl_top = Ly + 0.325
    Diamond(ax, Lx, Ly, 2.0, 0.65, "原状态\n丢失?")
    Ly -= 0.325 + GAP

    # 切换跟踪模式
    sw_top = Ly + 0.375
    Box(ax, Lx, Ly, 2.8, 0.75,
        "切换跟踪模式:\ng_is_tracking=1  TIM4→30ms\nPC13=HIGH  LED灭+使能")
    Ly -= 0.375 + GAP

    # 测方向
    dir_top = Ly + 0.35
    Box(ax, Lx, Ly, BW, 0.7,
        "测方向: diff=fl-fr\n左近→DIR_LEFT  右近→DIR_RIGHT\n差≤5cm→DIR_CENTER")
    Ly -= 0.35 + GAP

    # 计算平均距离
    avg_top = Ly + BH/2
    Box(ax, Lx, Ly, BW, BH, "计算平均距离 (取有效侧均值)")
    Ly -= BH/2 + GAP

    # 执行移动策略
    mov_top = Ly + 0.5
    Box(ax, Lx, Ly, 2.9, 1.0,
        "执行移动策略:\n<20cm→VERY_SLOW  <50cm→SLOW\n<100cm→MEDIUM  >100cm→FAST\n左转/右转→PWM_TURN")
    Ly -= 0.5 + GAP

    # printf调试
    prf_top = Ly + BH/2
    Box(ax, Lx, Ly, BW, BH, "printf() 调试输出(L,R,dir,dist,st)")
    Ly -= BH/2
    L_bot = Ly

    # ========== NO 分支 (右侧) ==========
    Rx = 3.8
    Ry = y

    # 子判断: 原状态跟踪?
    wt_top = Ry + 0.325
    Diamond(ax, Rx, Ry, 2.0, 0.65, "原状态\n跟踪?")
    Ry -= 0.325 + GAP

    # 切换丢失模式
    lost_top = Ry + 0.45
    Box(ax, Rx, Ry, 2.8, 0.9,
        "切换丢失模式:\ng_is_tracking=0  CAR_LOST\nMotor_Stop()  PC13=LOW\nTIM4_SetPeriod(50ms)")
    Ry -= 0.45
    R_bot = Ry

    # ========== 合并 → HAL_Delay ==========
    merge_cy = min(L_bot, R_bot) - 0.45
    merge_top = merge_cy + BH/2
    merge_bot = merge_cy - BH/2
    Box(ax, x0, merge_cy, BW, BH, "HAL_Delay(10ms)")

    # ==================== 连线 ====================

    # 初始化序列
    for i in range(len(pos) - 1):
        V(ax, x0, pos[i][0] - pos[i][1], pos[i+1][0] + pos[i+1][1])

    # 最后初始化 → while
    V(ax, x0, init_last[0] - init_last[1], while_cy + BH/2)

    # while → 读取距离
    V(ax, x0, while_cy - BH/2, read_cy)

    # 读取距离 → 消抖 → 超时 → 菱形
    for i in range(len(pos) - 1):
        if i >= 14:  # 从read开始到timeout
            V(ax, x0, pos[i][0] - pos[i][1], pos[i+1][0] + pos[i+1][1])
    V(ax, x0, pos[-1][0] - pos[-1][1], dec_cy)

    # 决策分叉线
    fork_y = dec_cy - DH/2 - 0.2
    R(ax, [(x0, dec_cy - DH/2), (x0, fork_y), (Lx, fork_y), (Lx, wl_top)])
    R(ax, [(x0, dec_cy - DH/2), (x0, fork_y), (Rx, fork_y), (Rx, wt_top)])
    T(ax, -1.5, dec_cy - 0.1, "Y")
    T(ax, 1.5, dec_cy - 0.1, "N")

    # -- YES分支 --
    # 菱形"丢失?" → Y → 切换跟踪
    V(ax, Lx, wl_top - 0.325 - GAP, sw_top)
    T(ax, Lx - 1.1, wl_top - 0.05, "Y")
    # 菱形"丢失?" → N → 直接到测方向
    # N: 不切换，直接往下走到测方向
    R(ax, [(Lx, wl_top - 0.325), (Lx - 1.2, wl_top - 0.325),
           (Lx - 1.2, dir_top + 0.35), (Lx, dir_top + 0.35)])
    T(ax, Lx + 0.9, wl_top - 0.05, "N")

    # 切换跟踪 → 测方向
    V(ax, Lx, sw_top - 0.375, dir_top)
    # 测方向 → 平均距离 → 移动 → printf
    V(ax, Lx, dir_top - 0.35, avg_top)
    V(ax, Lx, avg_top - BH, mov_top)
    V(ax, Lx, mov_top - 0.5, prf_top)

    # -- NO分支 --
    # 菱形"跟踪?" → Y → 切换丢失
    V(ax, Rx, wt_top - 0.325 - GAP, lost_top)
    T(ax, Rx - 1.1, wt_top - 0.05, "Y")
    # 菱形"跟踪?" → N → 直接到delay
    R(ax, [(Rx, wt_top - 0.325), (Rx + 1.2, wt_top - 0.325),
           (Rx + 1.2, merge_top + 0.1), (x0, merge_top + 0.1), (x0, merge_top)])
    T(ax, Rx + 0.9, wt_top - 0.05, "N")

    # 切换丢失 → delay
    V(ax, Rx, lost_top - 0.45, merge_top)

    # printf → delay
    R(ax, [(Lx, prf_top - BH), (Lx, merge_top + 0.1),
           (x0, merge_top + 0.1), (x0, merge_top)])

    # delay → 循环回到 while 入口
    R(ax, [(x0, merge_bot), (x0, merge_bot - 0.3),
           (-5.5, merge_bot - 0.3), (-5.5, read_cy), (-BW/2, read_cy)])
    T(ax, -5.5, merge_bot - 0.3, "循环", fs=6)

    add_bottom_label(ax, "—— 主程序 (main) ——")

    fig.savefig(BASE + "7qy_flowchart_main.svg", dpi=150,
                bbox_inches="tight", facecolor="white", edgecolor="none")
    fig.savefig(BASE + "7qy_flowchart_main.png", dpi=150,
                bbox_inches="tight", facecolor="white", edgecolor="none")
    plt.close(fig)
    print("已生成: 7qy_flowchart_main.svg/png")


# ==================================================================
#  2. TIM4 周期中断流程图
# ==================================================================

def draw_tim4():
    fig, ax = plt.subplots(figsize=(9, 16))
    ax.set_xlim(-4.5, 4.5)
    ax.set_ylim(-1, 16)
    ax.set_aspect("equal")
    ax.axis("off")

    BH, DW, DH = 0.55, 2.2, 0.7
    SW, SH = 2.2, 0.48
    GAP = 0.18

    y = 15.0

    Terminal(ax, 0, y, "中断入口");                  e1 = y; y -= SH/2 + GAP
    Box(ax, 0, y, 3.2, BH, "TIM4_IRQHandler()");    e2 = y; y -= BH/2 + GAP
    Box(ax, 0, y, 3.2, BH, "HAL_TIM_IRQHandler(&htim4)"); e3 = y; y -= BH/2 + GAP
    Box(ax, 0, y, 3.2, BH, "HAL_TIM_PeriodElapsedCallback()"); e4 = y; y -= BH/2 + GAP

    Diamond(ax, 0, y, DW, DH, "Instance\n== TIM4 ?"); d1 = y; y -= DH/2 + 0.3
    Diamond(ax, 0, y, 2.0, 0.65, "toggle\n== 0 ?");  d2 = y; y -= 0.325 + GAP

    Lx, Rx = -2.5, 2.5
    bl_top = y + BH/2
    Box(ax, Lx, y, 2.6, BH, "SR04_Trigger(&sr04_left)\n触发左超声波")
    br_top = y + BH/2
    Box(ax, Rx, y, 2.6, BH, "SR04_Trigger(&sr04_right)\n触发右超声波")
    y -= BH/2 + GAP

    Box(ax, 0, y, 3.2, BH, "toggle = !toggle  交替触发"); e5 = y; y -= BH/2 + GAP
    Terminal(ax, 0, y, "中断返回");                      e6 = y

    # -- 连线 --
    V(ax, 0, e1-SH/2, e2+BH/2)
    V(ax, 0, e2-BH/2, e3+BH/2)
    V(ax, 0, e3-BH/2, e4+BH/2)
    V(ax, 0, e4-BH/2, d1+DH/2)

    # Instance == TIM4? → Y 继续 / N 返回
    # Y: 向下到 toggle 判断
    V(ax, 0, d1-DH/2, d2+0.325)
    T(ax, 1.3, d1-0.05, "Y")
    # N: 跳到返回
    R(ax, [(d1+DW/2, d1), (d1+DW/2+0.5, d1),
           (d1+DW/2+0.5, e6), (SH/2, e6)])
    T(ax, d1+DW/2+0.5, d1+0.15, "N")

    # toggle 分叉
    fork_y = d2 - 0.325 - 0.2
    R(ax, [(0, d2-0.325), (0, fork_y), (Lx, fork_y), (Lx, bl_top)])
    R(ax, [(0, d2-0.325), (0, fork_y), (Rx, fork_y), (Rx, br_top)])
    T(ax, Lx-1.3, d2-0.05, "=0")
    T(ax, Rx+1.3, d2-0.05, "=1")

    # 两路合并 → toggle翻转
    R(ax, [(Lx, bl_top-BH), (Lx, e5+BH/2+GAP), (0, e5+BH/2+GAP), (0, e5+BH/2)])
    R(ax, [(Rx, br_top-BH), (Rx, e5+BH/2+GAP), (0, e5+BH/2+GAP), (0, e5+BH/2)])

    V(ax, 0, e5-BH/2, e6+SH/2)

    add_bottom_label(ax, "—— TIM4 周期中断 (HAL_TIM_PeriodElapsedCallback) ——")

    fig.savefig(BASE + "7qy_flowchart_tim4.svg", dpi=150,
                bbox_inches="tight", facecolor="white", edgecolor="none")
    fig.savefig(BASE + "7qy_flowchart_tim4.png", dpi=150,
                bbox_inches="tight", facecolor="white", edgecolor="none")
    plt.close(fig)
    print("已生成: 7qy_flowchart_tim4.svg/png")


# ==================================================================
#  3. TIM3 输入捕获中断流程图
# ==================================================================

def draw_tim3():
    fig, ax = plt.subplots(figsize=(12, 28))
    ax.set_xlim(-6, 6)
    ax.set_ylim(-1, 27)
    ax.set_aspect("equal")
    ax.axis("off")

    BH, DW, DH = 0.55, 2.2, 0.7
    SW, SH = 2.2, 0.48
    GAP = 0.18

    y = 26.0

    Terminal(ax, 0, y, "中断入口");                      e1 = y; y -= SH/2 + GAP
    Box(ax, 0, y, 3.2, BH, "TIM3_IRQHandler()");        e2 = y; y -= BH/2 + GAP
    Box(ax, 0, y, 3.2, BH, "HAL_TIM_IRQHandler(&htim3)"); e3 = y; y -= BH/2 + GAP
    Box(ax, 0, y, 3.2, BH, "HAL_TIM_IC_CaptureCallback()"); e4 = y; y -= BH/2 + GAP

    Diamond(ax, 0, y, DW, DH, "Instance\n== TIM3 ?");    d1 = y; y -= DH/2 + 0.3
    Diamond(ax, 0, y, DW, DH, "Channel ?");               ch_y = y; y -= DH/2 + GAP

    # CH1 / CH2 分支
    Lx, Rx = -3.2, 3.2
    hnd_top = y + BH/2
    Box(ax, Lx, y, 2.8, BH, "CH1: SR04_IC_IRQHandler(&sr04_left)")
    Box(ax, Rx, y, 2.8, BH, "CH2: SR04_IC_IRQHandler(&sr04_right)")
    y -= BH/2 + GAP

    # ===== CH1 展开细节 (左侧) =====
    val_top = y + BH/2
    Box(ax, Lx, y, 3.0, BH, "val = HAL_TIM_ReadCapturedValue()")
    y -= BH/2 + GAP

    state_top = y + DH/2
    Diamond(ax, Lx, y, 2.2, 0.7, "state ==\nWAIT_ECHO ?")
    sd_y = y
    y -= DH/2 + GAP

    # WAIT_ECHO 分支 (Y → 上升沿处理)
    rise_top = y + 0.35
    Box(ax, Lx, y, 2.8, 0.7,
        "capture_rise = val\nstate = CAPTURING\n切换极性为下降沿")
    y -= 0.35 + GAP

    # CAPTURING 分支 (N → 下降沿处理)
    fall_top = y + 0.425
    Box(ax, Lx, y, 3.2, 0.85,
        "delta = val - capture_rise\ndist = delta / 58.0\n2~400cm有效→保存距离\n无效→ERROR_DISTANCE\ndata_ready=1  state=IDLE\n切换极性为上升沿")
    y -= 0.425

    ret_y = y - 0.4
    Terminal(ax, Lx, ret_y, "中断返回")
    Terminal(ax, Rx, ret_y, "中断返回")

    # -- 连线 --
    V(ax, 0, e1-SH/2, e2+BH/2)
    V(ax, 0, e2-BH/2, e3+BH/2)
    V(ax, 0, e3-BH/2, e4+BH/2)
    V(ax, 0, e4-BH/2, d1+DH/2)

    # Instance == TIM3? → Y 继续 / N 返回
    V(ax, 0, d1-DH/2, ch_y+DH/2)
    T(ax, 1.3, d1-0.05, "Y")
    R(ax, [(d1+DW/2, d1), (d1+DW/2+0.6, d1),
           (d1+DW/2+0.6, ret_y), (SH/2, ret_y)])
    T(ax, d1+DW/2+0.6, d1+0.15, "N")

    # Channel 分叉
    fork_y = ch_y - DH/2 - 0.2
    R(ax, [(0, ch_y-DH/2), (0, fork_y), (Lx, fork_y), (Lx, hnd_top+BH/2)])
    R(ax, [(0, ch_y-DH/2), (0, fork_y), (Rx, fork_y), (Rx, hnd_top+BH/2)])
    T(ax, Lx-1.4, ch_y-0.05, "CH1", fs=6)
    T(ax, Rx+1.4, ch_y-0.05, "CH2", fs=6)

    # CH2 直接返回
    V(ax, Rx, hnd_top-BH, ret_y+SH/2)

    # CH1 展开
    V(ax, Lx, hnd_top-BH, val_top)
    V(ax, Lx, val_top-BH, state_top)

    # state 分叉
    # Y (WAIT_ECHO) → 上升沿处理
    sd_fork = sd_y + DH/2 + 0.15
    R(ax, [(Lx, sd_y+DH/2), (Lx, sd_fork),
           (Lx-1.2, sd_fork), (Lx-1.2, rise_top+0.35), (Lx, rise_top+0.35)])
    T(ax, Lx-1.3, sd_y+0.05, "Y", fs=6)

    # N (CAPTURING) → 下降沿处理
    V(ax, Lx, sd_y-DH/2, fall_top+0.425)
    T(ax, Lx+1.3, sd_y+0.05, "N", fs=6)

    # 上升沿处理 → 返回
    R(ax, [(Lx, rise_top-0.35), (Lx-1.2, rise_top-0.35),
           (Lx-1.2, ret_y), (Lx-SH/2, ret_y)])

    # 下降沿处理 → 返回
    R(ax, [(Lx, fall_top-0.425), (Lx, ret_y+SH/2)])

    add_bottom_label(ax, "—— TIM3 输入捕获中断 (HAL_TIM_IC_CaptureCallback) ——")

    fig.savefig(BASE + "7qy_flowchart_tim3.svg", dpi=150,
                bbox_inches="tight", facecolor="white", edgecolor="none")
    fig.savefig(BASE + "7qy_flowchart_tim3.png", dpi=150,
                bbox_inches="tight", facecolor="white", edgecolor="none")
    plt.close(fig)
    print("已生成: 7qy_flowchart_tim3.svg/png")


# ==================================================================
#  4. SysTick 中断流程图
# ==================================================================

def draw_systick():
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_xlim(-3.5, 3.5)
    ax.set_ylim(-1, 8)
    ax.set_aspect("equal")
    ax.axis("off")

    SH = 0.48
    BH = 0.55
    GAP = 0.2
    y = 7.0

    Terminal(ax, 0, y, "SysTick中断入口");  e1 = y; y -= SH/2 + GAP
    Box(ax, 0, y, 3.0, BH, "HAL_IncTick()\n增加系统tick计数(每1ms)"); e2 = y; y -= BH/2 + GAP
    Terminal(ax, 0, y, "中断返回");          e3 = y

    V(ax, 0, e1-SH/2, e2+BH/2)
    V(ax, 0, e2-BH/2, e3+SH/2)

    add_bottom_label(ax, "—— SysTick 中断 (HAL_IncTick) ——")

    fig.savefig(BASE + "7qy_flowchart_systick.svg", dpi=150,
                bbox_inches="tight", facecolor="white", edgecolor="none")
    fig.savefig(BASE + "7qy_flowchart_systick.png", dpi=150,
                bbox_inches="tight", facecolor="white", edgecolor="none")
    plt.close(fig)
    print("已生成: 7qy_flowchart_systick.svg/png")


# ==================================================================
#  5. 合并总图
# ==================================================================

def draw_all():
    fig, axes = plt.subplots(1, 4, figsize=(28, 36))
    plt.subplots_adjust(left=0.01, right=0.99, top=0.97, bottom=0.03, wspace=0.10)

    BH_val, DW_val, DH_val = 0.55, 2.2, 0.7
    SW_val, SH_val = 2.2, 0.48
    GAP = 0.16

    # ============ 图1: 主程序 ============
    ax = axes[0]
    ax.set_xlim(-5.5, 5.5); ax.set_ylim(-1, 53)
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("主程序 (main.c)", fontsize=13, fontweight="bold", pad=6)

    BW, BH = 3.0, BH_val
    DW, DH = 2.4, DH_val
    SW, SH = SW_val, SH_val
    x0 = 0; y = 52.0

    pos = []

    def s_term(txt):
        nonlocal y
        Terminal(ax, x0, y, txt)
        pos.append((y, SH/2)); y -= SH/2 + GAP

    def s_box(txt, w=BW, h=BH, fs=7.5, bold=False):
        nonlocal y
        Box(ax, x0, y, w, h, txt, fs=fs, bold=bold)
        pos.append((y, h/2)); y -= h/2 + GAP

    s_term("开始")
    s_box("HAL_Init()  系统初始化")
    s_box("SystemClock_Config()  72MHz")
    s_box("MX_GPIO_Init()  GPIO初始化")
    s_box("MX_TIM1_Init()  PWM电机驱动")
    s_box("MX_TIM3_Init()  输入捕获(超声波)")
    s_box("MX_USART1_UART_Init()  串口调试")
    s_box("MX_TIM4_Init()  周期定时器")
    s_box("SR04_Init(左) + SR04_Init(右)")
    s_box("HAL_TIMEx_PWMN_Start(CH1,CH2)")
    s_box("Motor_Stop()  PC13=LOW\nLED亮 + TB6612失能")
    s_box("TIM4_SetPeriod(50ms)  丢失搜索模式")
    s_box("HAL_TIM_Base_Start_IT(&htim4)")
    s_box("printf()  打印启动信息")

    init_last = pos[-1]
    y -= 0.1
    while_cy = y + BH/2
    Box(ax, x0, y, 2.8, BH, "while(1)  主循环入口", bold=True)
    y -= BH/2 + GAP

    read_cy = y + BH/2
    s_box("SR04_IsDataReady()  读取左右原始距离")
    s_box("距离消抖滤波 (5cm阈值)")
    s_box("超时保护 (100ms独立超时)")

    dec_cy = y + DH/2
    Diamond(ax, x0, y, DW, DH, "目标在\n2米内?")
    y -= DH/2 + 0.5

    Lx, Rx = -3.5, 3.5

    # YES分支
    Ly = y
    wl_top = Ly + 0.325
    Diamond(ax, Lx, Ly, 2.0, 0.65, "原状态\n丢失?")
    Ly -= 0.325 + GAP

    sw_top = Ly + 0.375
    Box(ax, Lx, Ly, 2.8, 0.75,
        "切换跟踪模式:\ng_is_tracking=1  TIM4→30ms\nPC13=HIGH  LED灭+使能")
    Ly -= 0.375 + GAP

    dir_top = Ly + 0.35
    Box(ax, Lx, Ly, BW, 0.7,
        "测方向: diff=fl-fr\n左近→LEFT  右近→RIGHT\n差≤5cm→CENTER")
    Ly -= 0.35 + GAP

    avg_top = Ly + BH/2
    Box(ax, Lx, Ly, BW, BH, "计算平均距离 (取有效侧均值)")
    Ly -= BH/2 + GAP

    mov_top = Ly + 0.5
    Box(ax, Lx, Ly, 2.9, 1.0,
        "执行移动策略:\n<20cm→VERY_SLOW  <50cm→SLOW\n<100cm→MEDIUM  >100cm→FAST\n左转/右转→PWM_TURN")
    Ly -= 0.5 + GAP

    prf_top = Ly + BH/2
    Box(ax, Lx, Ly, BW, BH, "printf() 调试输出")
    Ly -= BH/2
    L_bot = Ly

    # NO分支
    Ry = y
    wt_top = Ry + 0.325
    Diamond(ax, Rx, Ry, 2.0, 0.65, "原状态\n跟踪?")
    Ry -= 0.325 + GAP

    lost_top = Ry + 0.45
    Box(ax, Rx, Ry, 2.8, 0.9,
        "切换丢失模式:\ng_is_tracking=0  CAR_LOST\nMotor_Stop()  PC13=LOW\nTIM4→50ms")
    Ry -= 0.45
    R_bot = Ry

    merge_cy = min(L_bot, R_bot) - 0.4
    merge_top = merge_cy + BH/2
    merge_bot = merge_cy - BH/2
    Box(ax, x0, merge_cy, BW, BH, "HAL_Delay(10ms)")

    # 连线
    for i in range(len(pos) - 1):
        V(ax, x0, pos[i][0] - pos[i][1], pos[i+1][0] + pos[i+1][1])
    V(ax, x0, init_last[0] - init_last[1], while_cy + BH/2)
    V(ax, x0, while_cy - BH/2, read_cy)
    for i in range(14, len(pos) - 1):
        V(ax, x0, pos[i][0] - pos[i][1], pos[i+1][0] + pos[i+1][1])
    V(ax, x0, pos[-1][0] - pos[-1][1], dec_cy)

    fork_y = dec_cy - DH/2 - 0.2
    R(ax, [(x0, dec_cy-DH/2), (x0, fork_y), (Lx, fork_y), (Lx, wl_top)])
    R(ax, [(x0, dec_cy-DH/2), (x0, fork_y), (Rx, fork_y), (Rx, wt_top)])
    T(ax, -1.3, dec_cy-0.1, "Y"); T(ax, 1.3, dec_cy-0.1, "N")

    V(ax, Lx, wl_top-0.325-GAP, sw_top)
    R(ax, [(Lx, wl_top-0.325), (Lx-1.2, wl_top-0.325),
           (Lx-1.2, dir_top+0.35), (Lx, dir_top+0.35)])
    T(ax, Lx-1.1, wl_top-0.05, "Y"); T(ax, Lx+0.9, wl_top-0.05, "N")

    V(ax, Lx, sw_top-0.375, dir_top)
    V(ax, Lx, dir_top-0.35, avg_top)
    V(ax, Lx, avg_top-BH, mov_top)
    V(ax, Lx, mov_top-0.5, prf_top)

    V(ax, Rx, wt_top-0.325-GAP, lost_top)
    R(ax, [(Rx, wt_top-0.325), (Rx+1.2, wt_top-0.325),
           (Rx+1.2, merge_top+0.1), (x0, merge_top+0.1), (x0, merge_top)])
    T(ax, Rx-1.1, wt_top-0.05, "Y"); T(ax, Rx+0.9, wt_top-0.05, "N")

    V(ax, Rx, lost_top-0.45, merge_top)
    R(ax, [(Lx, prf_top-BH), (Lx, merge_top+0.1),
           (x0, merge_top+0.1), (x0, merge_top)])
    R(ax, [(x0, merge_bot), (x0, merge_bot-0.3),
           (-4.8, merge_bot-0.3), (-4.8, read_cy), (-BW/2, read_cy)])
    T(ax, -4.8, merge_bot-0.3, "循环", fs=6)

    ax.text(0.5, -0.03, "—— 主程序 (main) ——", transform=ax.transAxes,
            ha="center", fontsize=10, fontweight="bold", color="black")

    # ============ 图2: TIM4 中断 ============
    ax = axes[1]
    ax.set_xlim(-4, 4); ax.set_ylim(-1, 15)
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("TIM4 周期中断回调", fontsize=13, fontweight="bold", pad=6)

    y = 13.5
    Terminal(ax, 0, y, "TIM4中断入口");       t1 = y; y -= SH_val/2 + GAP
    Box(ax, 0, y, 3.0, BH_val, "HAL_TIM_IRQHandler(&htim4)"); t2 = y; y -= BH_val/2 + GAP
    Box(ax, 0, y, 3.0, BH_val, "HAL_TIM_PeriodElapsedCallback()"); t3 = y; y -= BH_val/2 + GAP

    Diamond(ax, 0, y, 2.0, 0.6, "Instance\n== TIM4 ?"); dia_ins = y; y -= 0.3 + GAP
    Diamond(ax, 0, y, 2.0, 0.6, "toggle\n== 0 ?");      dia_tog = y; y -= 0.3 + GAP

    Lx4, Rx4 = -2.3, 2.3
    bl_top = y + BH_val/2
    Box(ax, Lx4, y, 2.4, BH_val, "SR04_Trigger(&sr04_left)\n触发左超声波")
    br_top = y + BH_val/2
    Box(ax, Rx4, y, 2.4, BH_val, "SR04_Trigger(&sr04_right)\n触发右超声波")
    y -= BH_val/2 + GAP

    Box(ax, 0, y, 3.0, BH_val, "toggle = !toggle  交替触发"); t5 = y; y -= BH_val/2 + GAP
    Terminal(ax, 0, y, "中断返回"); t6 = y

    V(ax, 0, t1-SH_val/2, t2+BH_val/2)
    V(ax, 0, t2-BH_val/2, t3+BH_val/2)
    V(ax, 0, t3-BH_val/2, dia_ins+0.3)
    V(ax, 0, dia_ins-0.3, dia_tog+0.3)
    T(ax, 1.2, dia_ins-0.05, "Y")
    R(ax, [(dia_ins+1.0, dia_ins), (dia_ins+1.0+0.5, dia_ins),
           (dia_ins+1.0+0.5, t6), (SH_val/2, t6)])
    T(ax, dia_ins+1.0+0.5, dia_ins+0.15, "N")

    fork4 = dia_tog - 0.3 - 0.2
    R(ax, [(0, dia_tog-0.3), (0, fork4), (Lx4, fork4), (Lx4, bl_top)])
    R(ax, [(0, dia_tog-0.3), (0, fork4), (Rx4, fork4), (Rx4, br_top)])
    T(ax, Lx4-1.3, dia_tog-0.05, "=0"); T(ax, Rx4+1.3, dia_tog-0.05, "=1")

    R(ax, [(Lx4, bl_top-BH_val), (Lx4, t5+BH_val/2+GAP), (0, t5+BH_val/2+GAP), (0, t5+BH_val/2)])
    R(ax, [(Rx4, br_top-BH_val), (Rx4, t5+BH_val/2+GAP), (0, t5+BH_val/2+GAP), (0, t5+BH_val/2)])
    V(ax, 0, t5-BH_val/2, t6+SH_val/2)

    ax.text(0.5, -0.03, "—— TIM4中断 (HAL_TIM_PeriodElapsedCallback) ——",
            transform=ax.transAxes, ha="center", fontsize=10, fontweight="bold", color="black")

    # ============ 图3: TIM3 中断 ============
    ax = axes[2]
    ax.set_xlim(-5, 5); ax.set_ylim(-1, 24)
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("TIM3 输入捕获中断", fontsize=13, fontweight="bold", pad=6)

    y = 22.5
    Terminal(ax, 0, y, "TIM3中断入口");                s1 = y; y -= SH_val/2 + GAP
    Box(ax, 0, y, 3.0, BH_val, "HAL_TIM_IRQHandler(&htim3)"); s2 = y; y -= BH_val/2 + GAP
    Box(ax, 0, y, 3.0, BH_val, "HAL_TIM_IC_CaptureCallback()"); s3 = y; y -= BH_val/2 + GAP

    Diamond(ax, 0, y, 2.2, 0.7, "Instance\n== TIM3 ?"); d_ins = y; y -= DH_val/2 + 0.3
    Diamond(ax, 0, y, 2.2, 0.7, "Channel ?");           ch_y = y; y -= DH_val/2 + GAP

    Lx3, Rx3 = -2.8, 2.8
    hnd_top = y + BH_val/2
    Box(ax, Lx3, y, 2.6, BH_val, "CH1: SR04_IC_IRQHandler(&sr04_left)")
    Box(ax, Rx3, y, 2.6, BH_val, "CH2: SR04_IC_IRQHandler(&sr04_right)")
    y -= BH_val/2 + GAP

    val_top = y + BH_val/2
    Box(ax, Lx3, y, 2.8, BH_val, "val = HAL_TIM_ReadCapturedValue()")
    y -= BH_val/2 + GAP

    state_dia_y = y + DH_val/2
    Diamond(ax, Lx3, y, 2.2, 0.7, "state ==\nWAIT_ECHO ?")
    sd_y = y
    y -= DH_val/2 + GAP

    rise_top = y + 0.35
    Box(ax, Lx3, y, 2.6, 0.7,
        "capture_rise = val\nstate = CAPTURING\n切换极性为下降沿")
    y -= 0.35 + GAP

    fall_top = y + 0.425
    Box(ax, Lx3, y, 3.0, 0.85,
        "delta = val - capture_rise\ndist = delta / 58.0\n2~400cm有效→保存\n无效→ERROR_DISTANCE\ndata_ready=1  state=IDLE\n切换极性为上升沿")
    y -= 0.425

    ret_y = y - 0.3
    Terminal(ax, Lx3, ret_y, "中断返回")
    Terminal(ax, Rx3, ret_y, "中断返回")

    V(ax, 0, s1-SH_val/2, s2+BH_val/2)
    V(ax, 0, s2-BH_val/2, s3+BH_val/2)
    V(ax, 0, s3-BH_val/2, d_ins+DH_val/2)

    V(ax, 0, d_ins-DH_val/2, ch_y+DH_val/2)
    T(ax, 1.3, d_ins-0.05, "Y")
    R(ax, [(d_ins+1.1, d_ins), (d_ins+1.6, d_ins),
           (d_ins+1.6, ret_y), (SH_val/2, ret_y)])
    T(ax, d_ins+1.6, d_ins+0.15, "N")

    fork3 = ch_y - DH_val/2 - 0.2
    R(ax, [(0, ch_y-DH_val/2), (0, fork3), (Lx3, fork3), (Lx3, hnd_top+BH_val/2)])
    R(ax, [(0, ch_y-DH_val/2), (0, fork3), (Rx3, fork3), (Rx3, hnd_top+BH_val/2)])
    T(ax, Lx3-1.35, ch_y-0.05, "CH1", fs=6)
    T(ax, Rx3+1.35, ch_y-0.05, "CH2", fs=6)

    V(ax, Rx3, hnd_top-BH_val, ret_y+SH_val/2)
    V(ax, Lx3, hnd_top-BH_val, val_top)
    V(ax, Lx3, val_top-BH_val, state_dia_y)

    sd_fork = sd_y + DH_val/2 + 0.15
    R(ax, [(Lx3, sd_y+DH_val/2), (Lx3, sd_fork),
           (Lx3-1.0, sd_fork), (Lx3-1.0, rise_top+0.35), (Lx3, rise_top+0.35)])
    V(ax, Lx3, sd_y-DH_val/2, fall_top+0.425)
    T(ax, Lx3-1.15, sd_y+0.05, "Y", fs=6)
    T(ax, Lx3+1.15, sd_y+0.05, "N", fs=6)

    R(ax, [(Lx3, rise_top-0.35), (Lx3-1.0, rise_top-0.35),
           (Lx3-1.0, ret_y), (Lx3-SH_val/2, ret_y)])
    R(ax, [(Lx3, fall_top-0.425), (Lx3, ret_y+SH_val/2)])

    ax.text(0.5, -0.03, "—— TIM3中断 (HAL_TIM_IC_CaptureCallback) ——",
            transform=ax.transAxes, ha="center", fontsize=10, fontweight="bold", color="black")

    # ============ 图4: SysTick ============
    ax = axes[3]
    ax.set_xlim(-3.5, 3.5); ax.set_ylim(-1, 7.5)
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title("SysTick 定时器中断", fontsize=13, fontweight="bold", pad=6)

    y = 6.0
    Terminal(ax, 0, y, "SysTick中断入口"); t1s = y; y -= SH_val/2 + 0.2
    Box(ax, 0, y, 2.5, BH_val, "HAL_IncTick()\n增加系统tick计数(每1ms)"); t2s = y; y -= BH_val/2 + 0.2
    Terminal(ax, 0, y, "中断返回"); t3s = y

    V(ax, 0, t1s-SH_val/2, t2s+BH_val/2)
    V(ax, 0, t2s-BH_val/2, t3s+SH_val/2)

    ax.text(0.5, -0.03, "—— SysTick中断 (HAL_IncTick) ——",
            transform=ax.transAxes, ha="center", fontsize=10, fontweight="bold", color="black")

    fig.savefig(BASE + "7qy_flowchart.svg", dpi=150,
                bbox_inches="tight", facecolor="white", edgecolor="none")
    fig.savefig(BASE + "7qy_flowchart.png", dpi=150,
                bbox_inches="tight", facecolor="white", edgecolor="none")
    plt.close(fig)
    print("已生成: 7qy_flowchart.svg/png (总图)")


# ==================================================================
if __name__ == "__main__":
    draw_main()
    draw_tim4()
    draw_tim3()
    draw_systick()
    draw_all()
    print("全部流程图生成完毕!")
