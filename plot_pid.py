"""基本編の 3 枚を描く。図のラベルは英語（フォント環境に依存しないため）。

  pid_compare.png  … P / PI / PID の温度応答＋ヒーター出力
  pid_windup.png   … 積分ワインドアップ（アンチワインドアップ on/off）
  pid_kick.png     … 微分キック（誤差微分 vs 測定値微分）
"""
from __future__ import annotations

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from pid_thermal import ThermalPlant, PID, simulate

DT = 1.0
T_AMB = 10.0


def fig_compare():
    setpoint, duration = 40.0, 600.0
    configs = [
        ("P only", dict(Kp=0.030, Ki=0.0000, Kd=0.0), "#c0392b"),
        ("PI",     dict(Kp=0.030, Ki=0.0016, Kd=0.0), "#2980b9"),
        ("PID",    dict(Kp=0.090, Ki=0.0016, Kd=1.0), "#27ae60"),
    ]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.4, 6.4), sharex=True,
                                   gridspec_kw={"height_ratios": [2.0, 1.0]})
    ax1.axhline(setpoint, color="#7f8c8d", ls="--", lw=1.0, label="setpoint (40C)")
    for name, gains, color in configs:
        plant = ThermalPlant(T_amb=T_AMB, dt=DT)
        pid = PID(dt=DT, **gains)
        t, T, U, sp = simulate(pid, plant, setpoint, duration, DT)
        ax1.plot(t, T, color=color, lw=1.8, label=name)
        ax2.plot(t, U * 100.0, color=color, lw=1.4, label=name)
    ax1.set_ylabel("Temperature  [C]")
    ax1.set_title("Kotatsu heater under P / PI / PID  (1st-order lag + 8s dead time)")
    ax1.set_ylim(T_AMB - 2, setpoint + 8)
    ax1.legend(loc="lower right", fontsize=9)
    ax1.grid(alpha=0.3)
    ax2.set_ylabel("Heater  [%]")
    ax2.set_xlabel("Time  [s]")
    ax2.set_ylim(-5, 105)
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig("pid_compare.png", dpi=110)
    print("saved pid_compare.png")


def fig_windup():
    setpoint, duration = 45.0, 900.0
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.4, 6.4), sharex=True,
                                   gridspec_kw={"height_ratios": [2.0, 1.0]})
    ax1.axhline(setpoint, color="#7f8c8d", ls="--", lw=1.0, label="setpoint (45C)")
    for aw, color, name in [(False, "#c0392b", "no anti-windup"),
                            (True, "#27ae60", "with anti-windup")]:
        plant = ThermalPlant(T_amb=T_AMB, dt=DT)
        pid = PID(Kp=0.030, Ki=0.0016, Kd=0.0, dt=DT, anti_windup=aw)
        t, T, U, sp = simulate(pid, plant, setpoint, duration, DT)
        ax1.plot(t, T, color=color, lw=1.8, label=f"{name}  (peak {T.max():.1f}C)")
        ax2.plot(t, U * 100.0, color=color, lw=1.4, label=name)
    ax1.set_ylabel("Temperature  [C]")
    ax1.set_title("Integral windup: PI to a large step, heater saturates at 100%")
    ax1.set_ylim(T_AMB - 2, 57)
    ax1.legend(loc="upper right", fontsize=9)
    ax1.grid(alpha=0.3)
    ax2.set_ylabel("Heater  [%]")
    ax2.set_xlabel("Time  [s]")
    ax2.set_ylim(-5, 105)
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig("pid_windup.png", dpi=110)
    print("saved pid_windup.png")


def fig_kick():
    # 目標を 40 -> 44 に段差変更。上限を高く（10=1000%）取り、指令の生値を見る
    sp = np.concatenate([np.full(300, 40.0), np.full(300, 44.0)])
    fig, ax = plt.subplots(figsize=(8.4, 4.4))
    for dom, color, name in [(False, "#c0392b", "D on error  (kick)"),
                             (True, "#27ae60", "D on measurement")]:
        plant = ThermalPlant(T_amb=T_AMB, dt=DT)
        plant.T = 40.0
        pid = PID(Kp=0.090, Ki=0.0016, Kd=1.0, dt=DT, u_max=10.0,
                  derivative_on_measurement=dom)
        pid.i = 0.667  # 40C を保つ定常出力ぶん、積分に種を入れておく
        t, T, U, s = simulate(pid, plant, sp, 600, DT)
        ax.plot(t, U * 100.0, color=color, lw=1.8, label=name)
    ax.axvline(300, color="#7f8c8d", ls="--", lw=1.0)
    ax.text(302, 430, "setpoint step 40->44C", fontsize=9, color="#7f8c8d")
    ax.set_xlim(260, 380)
    ax.set_ylim(0, 560)
    ax.set_ylabel("Controller command  [%]  (before 0-100% limit)")
    ax.set_xlabel("Time  [s]")
    ax.set_title("Derivative kick: a setpoint step spikes the command if D acts on error")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig("pid_kick.png", dpi=110)
    print("saved pid_kick.png")


if __name__ == "__main__":
    fig_compare()
    fig_windup()
    fig_kick()
