# pid-lab — learning P / PI / PID from a kotatsu

**English** | [日本語](#日本語)

A small lab that checks what P → PI → PID actually buy you, **in waveforms rather than equations**, using temperature control (a kotatsu = first-order lag + dead time) as the subject. No Laplace transforms or transfer functions — everything runs as time-domain difference updates (Euler method), so the derivative reads as a "slope" and the integral as an "accumulation."

Write-ups:
**English** → https://logicia32.hashnode.dev/learning-p-pi-pid-from-a-kotatsu ·
**日本語** → https://zenn.dev/logicia32/articles/2026-07-06-pid-kotatsu

Three points form the backbone:

- **P** alone never reaches the target — a steady-state error (offset) remains
- Adding **I**, the accumulated error erases the residual
- Adding **D** makes it easier to curb the overshoot when P is pushed harder

Plus two practical gotchas: **integral windup** (and anti-windup), and **derivative kick** (and avoiding it by differentiating the measurement).

## Contents

| File | Role |
|---|---|
| `pid_thermal.py` | The kotatsu thermal model + PID. `python pid_thermal.py` prints the P/PI/PID comparison table (offset, overshoot, settling time) |
| `plot_pid.py` | Generates the three figures (`pid_compare.png` / `pid_windup.png` / `pid_kick.png`) |

## Running

```bash
pip install -r requirements.txt
python pid_thermal.py    # P/PI/PID comparison table
python plot_pid.py       # output the three figures
```

## Caveat

This is an **idealized model** for checking, first-hand, how the control acts — not calibrated values from real hardware. It leaves out heat-capacity nonlinearity, sensor noise, heater rise characteristics, disturbances, and so on. The numbers are for grasping the direction and order of magnitude of "what affects what," not the exact figures.

MIT License.

---

## 日本語

# pid-lab — コタツで学ぶ P / PI / PID

温度制御（コタツ＝一次遅れ＋むだ時間）を題材に、P → PI → PID の効き目を
**式より波形で** 確かめる小さなラボです。ラプラス変換や伝達関数は使わず、
すべて時間領域の差分更新（オイラー法）で回すので、微分は「傾き」、
積分は「溜まり」くらいの感覚で読めます。

背骨は 3 つ：

- **P** だけだと目標に届かず、定常偏差（オフセット）が残る
- **I** を足すと、誤差の溜まりが残差を消す
- **D** を足すと、P を強めたときの行き過ぎを抑えやすい

さらに実務の勘所を 2 つ入れてあります：**積分ワインドアップ**（と
アンチワインドアップ）、**微分キック**（と測定値微分での回避）。

## 中身

| ファイル | 役割 |
|---|---|
| `pid_thermal.py` | コタツの熱モデル＋PID。`python pid_thermal.py` で P/PI/PID の定常偏差・行き過ぎ・整定時間の比較表が出る |
| `plot_pid.py` | 図を 3 枚生成（`pid_compare.png` / `pid_windup.png` / `pid_kick.png`） |

## 動かす

```bash
pip install -r requirements.txt
python pid_thermal.py    # P/PI/PID の比較表
python plot_pid.py       # 図を 3 枚出力
```

## 前提

これは制御の効き目を自分の手で確かめるための **理想化したモデル** です。
実機の校正値ではありません。熱容量の非線形、センサノイズ、ヒーターの
立ち上がり特性、外乱などは含めていません。数値は「何がどう効くか」の
向きと桁感を掴むためのものです。

MIT License.
