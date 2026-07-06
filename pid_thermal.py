"""コタツ（一次遅れ＋むだ時間の熱プラント）を、P→PI→PID で制御する。

数学はできるだけ薄く保つ。使うのは「微分＝傾き（前回との差）」と
「積分＝溜まり（誤差の足し上げ）」だけ。ラプラス変換も伝達関数も使わず、
すべて時間領域の差分更新（オイラー法）で回す。

    次の温度 = 今の温度 + Δt/τ ×（ -(今の温度 - 室温) + gain × ヒーター出力 ）

これを 1 秒刻みで繰り返すだけで、コタツの温まり方を再現できる。
むだ時間（熱が伝わるまでの遅れ）は、ヒーター出力を数秒ぶん遅らせて効かせる。
"""
from __future__ import annotations

import numpy as np


class ThermalPlant:
    """コタツ：一次遅れ＋むだ時間の熱モデル。

    τ·dT/dt = -(T - T_amb) + gain·u   （u：ヒーター出力 0..1）

    を差分で回す。gain はヒーター全開（u=1）で室温から何℃上げられるか。
    定常では T = T_amb + gain·u になる。
    """

    def __init__(self, T_amb=10.0, gain=45.0, tau=60.0, dead_time=8.0, dt=1.0, T0=None):
        self.T_amb = T_amb
        self.gain = gain
        self.tau = tau
        self.dt = dt
        self.T = T_amb if T0 is None else T0
        n_delay = max(0, int(round(dead_time / dt)))
        self.buf = [0.0] * n_delay  # むだ時間バッファ（N ステップ前の出力が今効く）

    def step(self, u):
        u = min(1.0, max(0.0, u))  # ヒーターは 0..100% しか出せない
        if self.buf:
            self.buf.append(u)
            u_eff = self.buf.pop(0)
        else:
            u_eff = u
        self.T += self.dt / self.tau * (-(self.T - self.T_amb) + self.gain * u_eff)
        return self.T


class PID:
    """時間領域の PID。P＝誤差×定数、I＝誤差の溜まり、D＝測定値の傾き。

    実務の勘所を 2 つ入れてある：
      - アンチワインドアップ：出力が飽和し、なお同じ向きへ押している間は積分を溜めない
        （溜め込むと、あとで大きく行き過ぎる ＝ ワインドアップ）。
      - 微分は測定値で取る（誤差ではなく）：目標を急に変えても D が跳ねない
        （＝微分キックを避ける）。
    """

    def __init__(self, Kp=0.0, Ki=0.0, Kd=0.0, dt=1.0, u_min=0.0, u_max=1.0,
                 anti_windup=True, derivative_on_measurement=True):
        self.Kp, self.Ki, self.Kd = Kp, Ki, Kd
        self.dt = dt
        self.u_min, self.u_max = u_min, u_max
        self.anti_windup = anti_windup
        self.derivative_on_measurement = derivative_on_measurement
        self.reset()

    def reset(self):
        self.i = 0.0
        self.prev_meas = None
        self.prev_err = None

    def update(self, setpoint, meas):
        err = setpoint - meas

        # P：今ずれている分だけ押す
        P = self.Kp * err

        # D：変化の速さ。測定値の傾きで取ると、目標段差で跳ねない
        if self.derivative_on_measurement:
            d = 0.0 if self.prev_meas is None else -(meas - self.prev_meas) / self.dt
        else:
            d = 0.0 if self.prev_err is None else (err - self.prev_err) / self.dt
        D = self.Kd * d

        # I：誤差が残る限り溜まり続ける（＝残差を消す力）。まず暫定で更新
        i_trial = self.i + self.Ki * err * self.dt
        u_unsat = P + i_trial + D
        u = min(self.u_max, max(self.u_min, u_unsat))

        # アンチワインドアップ：飽和して、さらに同じ向きに押している間は溜めない
        if self.anti_windup:
            pushing_past_max = u_unsat > self.u_max and err > 0
            pushing_past_min = u_unsat < self.u_min and err < 0
            if not (pushing_past_max or pushing_past_min):
                self.i = i_trial
        else:
            self.i = i_trial

        self.prev_meas = meas
        self.prev_err = err
        return u


def simulate(pid, plant, setpoint, duration, dt=1.0):
    """setpoint（定数 or 配列）で duration 秒ぶん回し、時刻・温度・出力・目標を返す。"""
    n = int(round(duration / dt))
    t = np.arange(n) * dt
    sp = np.full(n, setpoint, dtype=float) if np.isscalar(setpoint) else np.asarray(setpoint, float)
    T = np.zeros(n)
    U = np.zeros(n)
    meas = plant.T
    for k in range(n):
        u = pid.update(sp[k], meas)
        meas = plant.step(u)
        T[k] = meas
        U[k] = u
    return t, T, U, sp


def _metrics(t, T, sp):
    """定常偏差・オーバーシュート・整定時間（目標±2%）をざっくり測る。"""
    final_sp = sp[-1]
    steady = T[int(len(T) * 0.9):].mean()
    offset = final_sp - steady
    overshoot = max(0.0, T.max() - final_sp)
    band = 0.02 * final_sp
    settled = np.where(np.abs(T - final_sp) > band)[0]
    settle_t = t[settled[-1]] if len(settled) else 0.0
    return offset, overshoot, settle_t


if __name__ == "__main__":
    dt = 1.0
    T_amb, setpoint, duration = 10.0, 40.0, 600.0

    configs = [
        ("P  only", dict(Kp=0.030, Ki=0.0,    Kd=0.0)),
        ("PI",      dict(Kp=0.030, Ki=0.0016, Kd=0.0)),
        ("PID",     dict(Kp=0.090, Ki=0.0016, Kd=1.0)),
    ]

    print(f"コタツ: 室温{T_amb:.0f}℃ → 目標{setpoint:.0f}℃  (一次遅れτ=60s + むだ時間8s)")
    print(f"{'制御':>8} | {'定常偏差':>8} | {'行き過ぎ':>8} | {'整定(±2%)':>9}")
    print("-" * 44)
    for name, g in configs:
        plant = ThermalPlant(T_amb=T_amb, dt=dt)
        pid = PID(dt=dt, **g)
        t, T, U, sp = simulate(pid, plant, setpoint, duration, dt)
        offset, overshoot, settle_t = _metrics(t, T, sp)
        print(f"{name:>8} | {offset:6.2f}℃ | {overshoot:6.2f}℃ | {settle_t:7.0f}s")
