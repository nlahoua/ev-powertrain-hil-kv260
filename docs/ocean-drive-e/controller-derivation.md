<!-- SPDX-License-Identifier: MIT -->
# Field-Oriented Control (FOC) Analytical Design & Bandwidth Derivation (`CTL-03`, `CTL-04`, `CTL-06`, `VAL-04`, `VAL-05`)

This document derives the exact parameter-based controller gains, MTPA / field-weakening geometry, digital delay stability margin, and high-frequency injection (HFI) lock-in observer implemented in [`firmware/r5f/foc_core.c`](../../firmware/r5f/foc_core.c).

---

## 1. IPMSM Plant Equations in Synchronous $dq$ Coordinates (`SIM-03`)

With amplitude-invariant Clarke transformation ($i_\alpha = i_a$, $i_\beta = (i_a + 2 i_b)/\sqrt{3}$) and Park rotation by electrical angle $\theta_{el} = p\,\theta_m$:

$$
\begin{aligned}
u_d &= R_s(T_w)\, i_d + L_d \frac{di_d}{dt} - \omega_{el} L_q i_q \\
u_q &= R_s(T_w)\, i_q + L_q \frac{di_q}{dt} + \omega_{el} \left(L_d i_d + \psi_{PM}(T_m)\right) \\
T_e &= \frac{3}{2}\, p \left(\psi_{PM}(T_m)\, i_q + (L_d - L_q)\, i_d i_q\right)
\end{aligned}
$$

For **Parameter Set P1** ($p = 4$, $R_s = 10\,\text{m}\Omega$, $L_d = 0.2\,\text{mH}$, $L_q = 0.5\,\text{mH}$, $\psi_{PM} = 0.070\,\text{Vs}$, $V_{dc} = 400\,\text{V}$, $I_{\max} = 400\,\text{A}$, $f_{pwm} = 20\,\text{kHz}$, $T_s = 50\,\mu\text{s}$):

- Electrical plant poles:
  - $d$-axis: $\omega_{p,d} = R_s / L_d = 0.010 / 0.0002 = 50\,\text{rad/s}$ ($7.96\,\text{Hz}$)
  - $q$-axis: $\omega_{p,q} = R_s / L_q = 0.010 / 0.0005 = 20\,\text{rad/s}$ ($3.18\,\text{Hz}$)
- Characteristic current: $I_{ch} = \psi_{PM} / L_d = 0.070 / 0.0002 = 350.0\,\text{A} < I_{\max}$ (enabling smooth field weakening and MTPV up to $12{,}000\,\text{rpm}$).

---

## 2. Analytical Current-Loop PI Design (`CTL-04`)

### 2.1 Feed-Forward Cross-Coupling Decoupling

Applying state feedback decoupling:

$$
u_d^* = u_{d,\text{PI}} - \omega_{el} L_q i_q, \qquad
u_q^* = u_{q,\text{PI}} + \omega_{el}\left(L_d i_d + \psi_{PM}\right)
$$

reduces the decoupled plant on each axis $x \in \{d, q\}$ to a first-order RL transfer function:

$$
G_{p,x}(s) = \frac{1}{L_x s + R_s}
$$

### 2.2 Pole-Zero Cancellation for Target Bandwidth $f_{bw}$ (`1 kHz` default)

Choose a parallel PI controller $C_x(s) = K_{p,x} + K_{i,x}/s$ whose zero $-K_{i,x}/K_{p,x}$ cancels the motor electrical pole $-R_s/L_x$:

$$
\omega_{bw} = 2\pi f_{bw}, \qquad
K_{p,x} = \omega_{bw} L_x, \qquad
K_{i,x} = \omega_{bw} R_s
$$

For **P1** at $f_{bw} = 1{,}000\,\text{Hz}$ ($\omega_{bw} = 6283.19\,\text{rad/s}$):

| Axis | $L_x$ | $K_{p,x} = \omega_{bw} L_x$ | $K_{i,x} = \omega_{bw} R_s$ |
|---|---:|---:|---:|
| **$d$-axis** | $0.2\,\text{mH}$ | $1.2566\,\text{V/A}$ | $62.832\,\text{V/(A}\cdot\text{s)}$ |
| **$q$-axis** | $0.5\,\text{mH}$ | $3.1416\,\text{V/A}$ | $62.832\,\text{V/(A}\cdot\text{s)}$ |

Because the zero cancels the plant pole, the **continuous open-loop transfer function** collapses to a pure integrator with crossover frequency $\omega_c = \omega_{bw}$:

$$
L_{\text{cont}}(s) = C_x(s) G_{p,x}(s) = \frac{\omega_{bw}}{s}
$$

---

## 3. Digital Delay & Stability Margin Prediction (`CTL-02`, `CTL-07`, `VIS-04`, `VAL-05`)

In double-buffered center-aligned PWM (`f_pwm = 20 kHz`, $T_s = 50\,\mu\text{s}$):
1. Currents are sampled at PWM midpoint; new duty cycles computed during the ISR take effect at the **next** PWM period boundary: **1.0 $T_s$ computational/update delay**.
2. The PWM zero-order-hold (ZOH) over one switching period introduces an average phase lag of **0.5 $T_s$**.
3. Total nominal loop delay: $T_d = (1.5 + N_{\text{extra}})\,T_s$, where $N_{\text{extra}} \in \{0..8\}$ is live-adjustable in Act 2 (`CTL-07`).

The predicted open-loop frequency response with delay is:

$$
L(j\omega) = \frac{\omega_{bw}}{j\omega}\, e^{-j\omega T_d}
$$

- **Predicted 0 dB gain crossover frequency:** $f_c = f_{bw} = 1{,}000\,\text{Hz}$ (invariant to pure delay!).
- **Predicted phase margin (PM):**

$$
\text{PM} = 90^\circ - \omega_{bw} T_d \cdot \frac{180^\circ}{\pi} = 90^\circ - 360^\circ f_{bw} T_d
$$

| Extra Delay $N_{\text{extra}}$ | Total $T_d$ | Predicted Crossover $f_c$ | Predicted Phase Margin | Act 2 Behavior |
|---:|---:|---:|---:|---|
| `0` (nominal) | $1.5\,T_s = 75\,\mu\text{s}$ | `1,000 Hz` | **`63.0°`** | Well-damped, minimal overshoot |
| `1` | $2.5\,T_s = 125\,\mu\text{s}$ | `1,000 Hz` | **`45.0°`** | Noticeable resonant peak in Bode |
| `2` | $3.5\,T_s = 175\,\mu\text{s}$ | `1,000 Hz` | **`27.0°`** | Pronounced oscillatory ringing |
| `3` | $4.5\,T_s = 225\,\mu\text{s}$ | `1,000 Hz` | **`9.0°`** | Near stability boundary |
| `4` | $5.5\,T_s = 275\,\mu\text{s}$ | `1,000 Hz` | **`-9.0°`** | Unstable oscillation (`VIS-04` live demo!) |

With back-calculation anti-windup (`K_aw = 1 / K_p`), the integrator tracks SVPWM voltage hexagon saturation without windup during torque transients or field weakening.

---

## 4. MTPA, Current Circle & Field-Weakening Voltage Ellipse (`CTL-03`, `VIS-02`, `VAL-04`)

### 4.1 Maximum Torque Per Ampere (MTPA)

For an interior PMSM with $\Delta L = L_d - L_q = -0.3\,\text{mH} < 0$, minimizing $i_d^2 + i_q^2$ subject to fixed torque $T_e = \frac{3}{2}p(\psi_{PM} i_q + \Delta L\, i_d i_q)$ yields the exact analytical MTPA locus:

$$
i_d = \frac{-\psi_{PM} + \sqrt{\psi_{PM}^2 + 4\,\Delta L^2\, i_q^2}}{2\,\Delta L} \le 0
$$

At $I_s = 360\,\text{A}$ peak ($20\,^\circ\text{C}$): $i_d = -202.82\,\text{A}$, $i_q = 297.43\,\text{A}$, yielding $T_e = 233.50\,\text{N}\cdot\text{m}$ (`46.5%` reluctance torque).

### 4.2 Voltage-Ellipse Field Weakening & Corner Speed

With Space Vector Modulation, the linear fundamental phase voltage limit is $V_{\max} = V_{dc}/\sqrt{3} \approx 230.94\,\text{V}$ (scaled by a configurable safety margin $v_{\text{util}} \in [0.95, 1.0]$). In steady state (neglecting $R_s$ drop for the geometric ellipse):

$$
\left(\omega_{el} L_q i_q\right)^2 + \left(\omega_{el}\left(L_d i_d + \psi_{PM}\right)\right)^2 \le V_{\max}^2
$$

Dividing by $\omega_{el}^2$ defines an ellipse in the $(i_d, i_q)$ plane centered at $(-I_{ch}, 0) = (-350\,\text{A}, 0)$ whose semi-axes **shrink inversely with speed $\omega_{el}$** (visualized live in `VIS-02`!). When the MTPA point lies outside the shrinking ellipse, the controller projects $(i_d^*, i_q^*)$ onto the intersection of the voltage ellipse and current limit circle $i_d^2 + i_q^2 \le I_{\max}^2$.

For **P1** at $I_s = 360\,\text{A}$ MTPA, the analytical corner speed where the MTPA operating point first touches the voltage ellipse is **`3,596.1 rpm`** ($V_{\max} = 230.94\,\text{V}$, `87.93 kW`), or **`3,450.7 rpm`** at $v_{\text{util}} = 0.96$.

---

## 5. Sensorless HFI Lock-In & PLL Observer (`CTL-06`, `VIS-05`, `VAL-08`)

Because $L_d \neq L_q$ (saliency ratio $L_q / L_d = 2.5$), injecting a high-frequency sinusoidal voltage carrier $u_{dh} = V_h \cos(\omega_h t)$ ($f_h = 1\,\text{kHz}$, $V_h \approx 25\,\text{V}$) along the estimated $\hat{d}$-axis induces a high-frequency current response in the estimated $\hat{q}$-axis proportional to the angle error $\Delta\theta = \theta_{el} - \hat{\theta}_{el}$:

$$
i_{\hat{q},h}(t) \approx \frac{V_h}{\omega_h} \cdot \frac{L_d - L_q}{2 L_d L_q}\, \sin(2\Delta\theta)\, \sin(\omega_h t)
$$

Synchronous lock-in demodulation multiplies the band-passed $i_{\hat{q}}$ by $\sin(\omega_h t)$ and applies a low-pass filter, recovering the clean error signal $\varepsilon \propto \sin(2\Delta\theta) \approx 2\Delta\theta$ (plotted against the theoretical $\sin(2\Delta\theta)$ curve in `VIS-05`), which drives a PI Phase-Locked Loop (PLL) down to standstill (`0 rpm`)! Above ~10 % rated speed (`1,200 rpm`), the observer smoothly cross-fades to an active-flux / back-EMF observer.
