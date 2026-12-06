# PID sizing for the ball-on-plate maze — simulation study (e0r0, 6 December 2026)

**Enrico Ganora, with Claude (AI assistant)**

Project: "Visión por Computador" team project (UPM). A 2-DOF ball-on-plate maze: a tilting plate driven by two MG945 servos, an ESP32 that generates the servo PWM, a USB webcam, and a PID controller in Python. Work done on 6 December 2026, **in simulation only** (no hardware was available that day).

## Abstract

The PID that stabilises the ball on the plate failed in the closed-loop run of 2 December. This report shows that the measured loop delay is enough to explain it, and proposes new gains. We built the smallest model that can size a PID (one plate axis: ball, plate, and the controller as the code implements it, except the two items listed in section 3.5) in MATLAB and Simulink, in four steps: ball physics, PID without delay, camera sampling and loop delay, and finally saturation, servo and plate backlash. The 2 December gains are stable on paper but fall apart once the measured loop delay (121 ms) is included. Gains sized for that delay are lower, by about a factor 5 for kp and kd and about 3 for ki (kp 0.035, ki 0.0034, kd 0.0275). With those gains the 2° backlash of the plate becomes the real obstacle: the plate, resting in the middle of the gap, does not move for errors below 29 mm. Compensating the backlash in software removes the obstacle in simulation. Several quantities rest on a single run or on assumptions and must be measured on the bench; they are listed at the end of the summary.

## Summary of results

**Proposed gains (per axis, in the units of `src/control.py`):** kp = 0.035 °/mm, ki = 0.0034 °/(mm·s), kd = 0.0275 °/(mm/s). kp and kd are about 5 times lower than the gains of the 2 December run (kp 0.18, kd 0.12), ki about 3 times lower (0.01). They were sized for a delay of 150 ms with overshoot ≤ 10% on a 20 mm step, and they tolerate delays up to 303 ms.

**Main findings**

1. **Model.** Per axis, the ball acceleration is proportional to the plate tilt: $K_g = 102.7$ mm/s² per degree, for a hollow ball (assumption). The ball is a double integrator.
2. **Without delay every set of gains tried so far is stable.** The 2 December gains are too high for the measured delay: the failure is consistent with the delay, not with the gains alone.
3. **Loop delay $L = 121$ ms** (2.5 frames of $T = 48$ ms), measured on the first step of the 2 December log. This comes from one run. The 231 ms used before is the *apparent* delay at command reversals, not the loop delay.
4. **The 2 December gains tolerate only 54 ms of delay**, so they are unstable at 121 ms. The gains planned for milestone M3 (kp 0.08 / ki 0 / kd 0.07) sit on the stability limit (they tolerate 122 ms) and oscillate in the model: 17% overshoot, 37.2 s to settle.
5. **Maximum stable kp** (PD, best kd): 0.172, 0.136, 0.102, 0.054 °/mm for $L$ = 100, 121, 150, 231 ms. Every millisecond of latency removed allows more gain.
6. **The blocker is the plate backlash.** With a backlash $b = 2^\circ$ (measured with a phone) the plate (resting in the middle of the gap, as in the model) does not move while the error is below $(b/2)/k_p$: 29 mm with the proposed gains, 12.5 mm with kp 0.08. The integral cannot help: `integral_limit` = 25 mm·s caps its contribution at 0.085°. With more integral the plate moves but a **limit cycle of 67 mm peak-to-peak** appears.
7. **Remedy: compensate the backlash in software.** Adding $\pm \hat b/2$ to the command, in the direction it is moving, makes the system behave almost as if there were no backlash: the ball is within ±2 mm of the target in 1.1 s, with a residual oscillation of 1.1 mm peak-to-peak caused by the servo dead band. It still works with 76 ms of extra delay (1.6 s).
8. **The three designs arrive at the same time; only the overshoot differs.** kp and kd are the same, so in the linear model the ball crosses the target after about 1.1–1.25 s in all of them. The time to enter ±2 mm jumps from 1.1 s to 3.6–3.8 s in the non-linear model only because the overshoot of the S ≤ 20% and 30% designs (3.6 and 5.5 mm) is larger than the 2 mm band, which is 10% of the step. More integral only speeds up the recovery from a plate that is 0.5° off level (20 s, then 8 s, then 5 s).
9. **Still unexplained:** camera latency and servo speed cannot be separated with the 2 December log; at command reversals the model reacts 76 ms earlier than the real run.
10. **Hypothesis that would change the conclusion:** if about 2.6° of the roll breakaway band (4.8°; the breakaway band is the command change needed after a reversal before the plate starts to move) is friction inside the roll servo, no small correction passes, even with backlash compensation.

**What must be measured on the bench, in this order:**
(1) slow ramp on roll, 0.1° at a time, with a phone on the plate, to see whether the roll servo has stiction;
(2) backlash per axis and per direction;
(3) total loop delay, at least 30 trials, steps of 1° and 4°, both directions;
(4) camera-only latency.

## 1. Introduction

### 1.1 The system and its loop

The ball rolls on a plate (220 × 220 mm) that carries the maze. A webcam sees the plate from above. The computer finds the ball, converts its position to millimetres, filters it, computes two tilt angles with a PID, and sends them to an ESP32 over a serial port. The ESP32 turns them into PWM pulses for two servos, which tilt the plate through a linkage. The tilt makes the ball roll, and the camera sees the result.

```
webcam (frame every T = 48 ms)
   → vision (ball detection, image → mm)
   → low-pass (EMA, cutoff parameter 4.5 Hz) and velocity
   → PID (src/control.py)
   → serial → ESP32 → PWM → servo → linkage (backlash) → plate
   → ball rolls
   → back to the webcam
```

Two properties of this loop dominate everything that follows. First, the camera is also the sampler: the controller runs once per frame, so $T$ = 48 ms is the control period. Second, the ball only shows the effect of a command after a delay: camera latency, serial transfer, PWM timing and servo travel all sit between the command and the next frame in which the ball visibly reacts.

### 1.2 Goal

Choose the three gains $k_p$, $k_i$, $k_d$ of the PID in `src/control.py`, for each plate axis (roll and pitch behave alike). The 2 December closed-loop run (gains 0.18 / 0.01 / 0.12) lost the ball after 1.9 s. The question is whether this is a matter of gains, of delay, or of mechanics.

### 1.3 Approach

- **Minimal model.** Only what changes the gains is modelled. Details are added only if they change the gains (decision D2).
- **Four steps**, each one a MATLAB script that also builds and runs a Simulink model: (1) ball physics; (2) PID without delay; (3) delay and sampling; (4) saturation, servo and backlash. Each step was checked before the next one started.
- **Course method.** The notation and tools of the digital control course (Digital Control Techniques & Architecture, DiCTAr): state space $\dot{\mathbf z} = A\mathbf z + Bu$, $y = C\mathbf z + Du$, transfer functions $G(s)$ and, once sampling enters, $G(z)$; pole placement; synthesis from transient requirements; MATLAB and Simulink. What comes from outside the course is labelled **external practice**.
- **Units.** Millimetres and seconds. The angle is in radians in step 1 and in **degrees from step 2 on**, so that $k_p$, $k_i$, $k_d$ come out directly in the units of the code ($k_p$ in °/mm, $k_i$ in °/(mm·s), $k_d$ in °/(mm/s)).
- **Every number has a source:** measured, declared by a manufacturer, calibrated on the 2 December run, or an **ASSUMPTION** (marked as such).
- **Every script checks itself** with `assert`: if a result does not match the formula, it stops.

The course material quoted in this report comes from the lecture notes of the courses, written in Italian. Every quotation is **translated into English**; formulas are kept exactly. Where the course does not cover a concept, the report says so and explains it from scratch, labelled *(not in the course notes)*.

### 1.4 What is out of scope

- The coupling between the two axes and the maze walls. The model is one axis; step 4 uses the y/roll axis, the one with a clean step in the 2 December log.
- Path planning and waypoint logic. The reference $r$ is a single fixed target, applied as a step.
- Camera noise (0.1 mm), the ball's rolling resistance (0.1°), the exact conditional anti-windup logic of the code (it only matters when the output saturates) and the height of the ball above the pivot axis (see section 4.7).
- Hardware measurements. Nothing here was measured on the bench on 6 December; the only measured data are from the 2 December run.
- Predictors (Smith predictor, state estimator) and a loop on the plate angle. They are options for later (section 8).

## 2. Notation

One axis at a time; roll and pitch use the same symbols and the same numbers.

| Symbol | Meaning | Unit |
|---|---|---|
| $x$ | position of the ball along the axis | mm |
| $v = \dot x$ | velocity of the ball | mm/s |
| $\theta$ | tilt of the plate on that axis (roll or pitch). $\theta \gt  0$ means the $+x$ side is lower, so the ball rolls toward $+x$ | rad in step 1; degrees in the code and from step 2 |
| $K$, $K_g$ | acceleration of the ball per unit of tilt: $K$ per radian, $K_g = K\pi/180$ per degree | mm/s² per rad; mm/s² per degree |
| $r$ | desired position (waypoint, reference) | mm |
| $e = r - x$ | error (in the code the filtered position replaces $x$) | mm |
| $\varepsilon$ (`eps0` in the scripts) | tilt of the plate when the command is zero: the plate is not perfectly level (what remains of the plate tilt after the trim) | degrees |
| trim (`roll_trim_deg`, `pitch_trim_deg`) | constant per-axis offset that the code adds to the command (roll: +2.0°) to cancel the tilt of the plate at zero command | degrees |
| $k_p$, $k_i$, $k_d$ | PID gains, as in `src/control.py` | °/mm, °/(mm·s), °/(mm/s) |
| $\zeta$, $\omega_n$, $p$ | desired poles: damping and natural frequency of the dominant pair; real pole of the integral | dimensionless, rad/s, rad/s |
| $T$ | camera frame period, equal to the controller step (from step 3). Value used: 48 ms | s |
| $L$ | loop delay: from the arrival of a frame at the PC to the arrival of the first frame that shows the effect of the command computed from it (camera + PC + serial + PWM + servo) | s |
| $\alpha$, $\beta = 1-\alpha$ | coefficients of the low-pass filter on the position: $f_k = \alpha y_k + (1-\alpha) f_{k-1}$ | dimensionless |
| $y_k$, $f_k$ | raw and filtered position at frame $k$ | mm |
| $f_c$ | cutoff parameter of the filter (`lpf_cutoff_hz`), 4.5 Hz: it sets $\alpha$ through $\alpha = \omega_c T/(1+\omega_c T)$; the $-3$ dB frequency of the discrete filter is lower (3.0 Hz, section 3.2) | Hz |
| $L_{act}$, $L_{cam}$ | delay after the PID (PC + serial + PWM period) and delay before the controller, in the camera (from step 4) | s |
| $w$ | maximum speed of the plate as moved by the servo | °/s |
| $\tau_s$ (`tauS`) | time constant of the servo while it moves (set to 10 ms, ASSUMPTION) | s |
| $b$, $\hat b$ | backlash of the plate (peak-to-peak); backlash compensated in the software (`bComp`) | degrees |
| $d_s$ | servo error below which the servo does not start (friction inside the servo) | degrees of plate |
| $\mathbf z$ | state vector of the continuous model ($[x;\ v]$ or $[x;\ v;\ \xi]$). Written in bold to avoid confusion with the variable $z$ of the Z-transform | — |
| $\xi$, $I$ | integral of the error: continuous state in the models, running sum $\sum e\ T$ in the code | mm·s |
| $m$, $R$, $J$, $\omega_b$, $F$, $g$ | ball mass, ball radius, moment of inertia, angular velocity of the ball, contact friction force, gravity (9810 mm/s²). The ball radius is written $R$ to avoid a clash with the reference $r$ | kg, mm, kg·mm², rad/s, N, mm/s² |
| $c$ | shape factor of the ball, $J = c\ m R^2$ | dimensionless |
| $S$, $t_{5}$ | overshoot of a step response (not the polynomial $S(z)$ of section 5.5); time after which the response stays within 5% of the final value | %, s |
| $z$ | variable of the Z-transform; $z^{-1}$ is a one-sample delay | — |
| $S \le x$% | label of a design: overshoot limit used to size $k_i$ | — |

The signs of the code (`invert_x`, `invert_y`) and the trim are applied only when the model is compared with the real run.

Two labels that appear in tables and figures come from the team's earlier work. **"2 Dec run"** is the real closed-loop run of 2 December (gains 0.18 / 0.01 / 0.12), logged frame by frame. **"e0r2"** is the label of an earlier team simulation, which includes backlash and friction; its best gain set (0.08 / 0 / 0.07, "least bad") is the one planned for milestone M3. This study replaces e0r2 for PID sizing.

**Arming** is the moment at which the controller starts sending commands to the ESP32 (the first command of the run); before it, the plate stays at its trim. **M3** is the next bench milestone of the team's paper-maze test plan: the first closed-loop run on the open plate (`--open-plate`), planned with the gains 0.08 / 0 / 0.07. **Delivery 3** is the final course deliverable, due on 26 January 2027: final documentation, code, demo video and oral defence.

## 3. The controller as implemented in the code

### 3.1 Intuition

The PID acts as a virtual spring, a virtual damper and a memory. The spring pulls the ball toward the target in proportion to the distance ($k_p$). The damper brakes it in proportion to its speed ($k_d$), which keeps it from swinging back and forth. The memory ($k_i$) slowly adds tilt while the ball is still off target, which is what fixes a plate that is not perfectly level.

> **Course notes — Diseño y control de robots (UPM), Topic 5 – Position control: Lyapunov stability and PD/PID control of robots, "PD control law".**
> For constant $q_d$: $\tau = K_p(q_d - q) - K_v\dot q$.
>
> The term $K_p\tilde q$ is a **virtual spring** that pulls the robot toward the desired point; the term $K_v\dot{\tilde q}$ is a **virtual damper** that avoids excessive oscillations. The larger $K_p$, the stronger the push to reach the position; the larger $K_v$, the stronger the brake against the velocity.

The same structure appears in the code, with the derivative acting on the measured velocity (the course writes it $-K_v\dot q$).

### 3.2 The law, frame by frame

For each axis, at every camera frame $k$ (period $T$), the code does the following six things, in this order.

**(a) Filter the position** with a first-order low-pass filter, an exponential moving average (EMA):

```math
f_k = \alpha\,y_k + (1-\alpha)\,f_{k-1}, \qquad \alpha = \dfrac{\omega_c T}{1+\omega_c T}, \qquad \omega_c = 2\pi f_c
```

**(b) Velocity by finite difference** of the *filtered* position:

```math
v_k = \dfrac{f_k - f_{k-1}}{T}
```

**(c) Error** with the filtered position: $e_k = r_k - f_k$.

**(d) Integral** as a running sum with a clamp, $I_k = \mathrm{clamp}\big(I_{k-1} + e_k T,\ \pm I_{max}\big)$, with $I_{max}$ = `integral_limit` = 25 mm·s, and the conditional anti-windup rule of section 3.4.

**(e) Control law**, then a clamp of the result to $\pm 6^\circ$ (`tilt_max_deg`):

```math
\boxed{\ \theta = k_p\,e + k_i \sum e\,T - k_d\,v_f\ }
```

**(f) Trim:** a constant per-axis offset is added, and the sum is clamped again to $\pm 6^\circ$. The roll trim of the 2 December run is $+2.0^\circ$; this is why, relative to the level plate, the real roll command spans $-6^\circ$ to $+4^\circ$ (the first clamp limits the PID output to $\pm 6^\circ$, the second limits the sum).

For the 2 December run the configuration was $k_p$ = 0.18, $k_i$ = 0.01, $k_d$ = 0.12, `integral_limit` = 25, `lpf_cutoff_hz` = 4.5.

**Numbers for the filter.** With $f_c$ = 4.5 Hz and $T$ = 48 ms, $\omega_c T = 1.357$ and $\alpha = 0.576$ (so $\beta = 0.424$): each new frame moves the estimate 57.6% of the way to the measurement. These are the numbers of an analogue prototype with a 4.5 Hz cutoff, whose time constant is $1/(2\pi f_c) = 35.4$ ms. The discretised filter is slower than that prototype, because $\omega_c T = 1.36$ is not small and backward Euler distorts the frequency axis: the pole $\beta = 0.424$ decays with an e-folding time of $-T/\ln\beta = 56$ ms, and the $-3$ dB frequency of $F(z)$ is 3.0 Hz (computed here). The models use $\alpha = 0.576$ exactly as the code does, so no result changes. In the code $\alpha$ is recomputed at every frame from the real elapsed time; the models use the fixed $T$ = 48 ms.

**Why the filter is an EMA** *(external practice; not in the course notes).* An EMA is the simplest low-pass filter that needs no history: one multiplication and one memory cell. The code derives $\alpha$ from the cutoff by a backward-Euler discretisation of $1/(1+\tau s)$ with $\tau = 1/\omega_c$, as stated in its own comments. The course notes contain the ingredients (a discrete pole $a$ gives the sequence $a^k$, whose Z-transform is $\frac{z}{z-a}$) but not the filter itself; here $a = \beta$.

**In the $z$ domain** (used from step 3 on), the three blocks are:

| Block | Time-domain form | Transfer function |
|---|---|---|
| EMA filter | $f_k = \alpha y_k + \beta f_{k-1}$ | $F(z) = \dfrac{\alpha z}{z - \beta}$ |
| Velocity | $v_k = (f_k - f_{k-1})/T$ | $\dfrac{z-1}{Tz}$, applied to the filtered position |
| Integral | $I_k = I_{k-1} + e_k T$ | $\dfrac{Tz}{z-1}$ |

### 3.3 Why the derivative acts on the measured velocity

Between waypoint changes the reference is constant, so $\dot e = -v$ and the two forms of the D action are identical. When the waypoint jumps, $\dot e$ would contain a spike ($\dot r$ is huge for one frame) and the command would kick; $-k_d v$ has no such spike. This is decision D5, and it also means the model reproduces the code that runs on the bench. The velocity is a difference of two filtered positions, so it is smoother than a difference of raw positions, but it also lags (the filter's lag is part of the loop in steps 3 and 4).

### 3.4 Anti-windup and the integral clamp

*Integral windup* *(the mechanism is not in the course notes; the notes only warn about it).*

> **Course notes — Diseño y control de robots (UPM), Topic 5 – Position control: Lyapunov stability and PD/PID control of robots, "PID control law".**
> The integrator can accumulate error even when the actuators are saturated (*integral windup*). The slides do not cover anti-windup; it is an additional applied concept to remember.

In words: if the command is stuck at its limit, the error persists, and the integral keeps growing. When the ball finally crosses the target, the stored integral keeps pushing and causes a large overshoot. The code uses **conditional integration**:

```
proposed = clamp(I + e*dt, ±integral_limit)
u_unsat  = kp*e + ki*proposed - kd*v
if |u_unsat| <= limit:                         I = proposed   # not saturated: integrate
elif (u_unsat >  limit and e < 0) or
     (u_unsat < -limit and e > 0):             I = proposed   # saturated, but the error pushes back
else:                                          keep the old I  # saturated and pushing further: freeze
u = clamp(kp*e + ki*I - kd*v, ±limit)
```

Two different protections are at work. The **static clamp** `integral_limit` bounds the contribution of the integral to $k_i \cdot 25$ at most: 0.25° for $k_i$ = 0.01 and only 0.085° for $k_i$ = 0.0034. This one matters a lot in step 4. The **conditional rule** only acts when the output saturates, which is rare with the small gains proposed here; it is not modelled (decision D2).

### 3.5 What the models keep

| Element of the code | Step 2 | Step 3 | Step 4 |
|---|---|---|---|
| law $\theta = k_p e + k_i\sum eT - k_d v_f$ | yes (continuous) | yes (discrete) | yes (discrete) |
| EMA filter and velocity by difference | no | yes | yes |
| integral clamp ±25 mm·s | no | no | yes |
| output clamp, trim | no | no | yes (as a saturation from −6° to +4°) |
| conditional anti-windup rule | no | no | no |
| $\alpha$ recomputed from the real frame time | no | no | no |

## 4. Step 1 — Ball on a tilted plate

Script `passo1_pallina.m`, Simulink model `modello_passo1.slx`.

### 4.1 Intuition

Tilt a plate and a ball rolls toward the low side. The steeper the tilt, the faster it speeds up. Keep the plate level and the ball stays where it is, whatever its position. So the plate does not tell the ball *where to be*: it tells it *how to accelerate*. The controller therefore has to do two jobs at once: push the ball toward the target and, a moment later, brake it before it overshoots.

The ball does not fall freely down the slope. It rolls, and part of the energy it gains goes into spinning instead of moving forward. A ball with its mass far from the centre (a hollow shell) spins up more "expensively" than a solid one, so it accelerates less.

### 4.2 Physics

Ball of mass $m$, radius $R$, moment of inertia $J$, on a plane tilted by $\theta$. Along the plane act gravity, $mg\sin\theta$, and the contact friction force $F$. The ball does not slide; the friction makes it rotate.

> **Course notes — MSMS (multibody mechanics course; the notes do not expand the acronym), lecture "MSMS 09 – Multibody Dynamics (Newton–Euler)".**
> Newton's equation (translation): $F_{net, ext} = \dot{p} = M a_C$.
> Euler's equation (rotation): $\tau_{net, ext} = \dot{L}^O + v_O \times p$. If $O$ = CoM or $O$ is static: $\tau_{net, ext} = \dot{L}^O$.

Applied to the ball (translation along the plane, rotation about its centre), plus the condition of pure rolling (no slipping: the contact point does not slide, so the translation speed equals $R$ times the spin):

```math
m\ddot x = mg\sin\theta - F, \qquad J\dot\omega_b = F\,R, \qquad \ddot x = R\,\dot\omega_b
```

The friction force $F$ appears in the first two equations with opposite roles: it slows the translation and speeds up the spin. Eliminating it ($F = J\ddot x / R^2$ from the second and third equations) gives

```math
m\ddot x + \dfrac{J}{R^2}\ddot x = mg\sin\theta \quad\Longrightarrow\quad \boxed{\ \ddot x = \dfrac{g}{1 + \frac{J}{mR^2}}\,\sin\theta = K\sin\theta \approx K\,\theta\ }
```

**Reading the formula.**

- Level plate ($\theta = 0$): $\ddot x = 0$, the ball stays where it is.
- Tilted plate: the ball accelerates toward the low side, less than in free fall, because part of the energy goes into rotation.
- Write $J = c\ mR^2$. Then $K = g/(1+c)$. A solid sphere has $c = 2/5$, so $K = \tfrac57 g$. A thin-walled hollow sphere has $c = 2/3$, so $K = \tfrac35 g$. The smaller $c$ is, the larger $K$.
- $\sin\theta \approx \theta$: at 6° the error is 0.18%, negligible within the ±6° limit of the firmware.

The values $c = 2/5$ and $c = 2/3$, and the elimination of $F$, are standard physics, not in the course notes. The course notes only contain the ingredients: Newton and Euler equations, the pure-rolling condition, and the fact that inertia depends on how mass is distributed.

### 4.3 State space

Take the state $\mathbf z = [x;\ v]$, the input $u = \theta$ and the output $y = x$ (what the camera measures):

```math
\dot{\mathbf z} = \begin{bmatrix}0 & 1\\ 0 & 0\end{bmatrix}\mathbf z + \begin{bmatrix}0\\ K\end{bmatrix}\theta, \qquad y = \begin{bmatrix}1 & 0\end{bmatrix}\mathbf z, \qquad G(s) = \dfrac{X(s)}{\Theta(s)} = \dfrac{K}{s^2}
```

This is the **double integrator**: two integrations in a row take tilt to acceleration, acceleration to velocity, velocity to position.

> **Course notes — Digital Control Techniques & Architecture (DiCTAr), Lecture 07 – Linear Quadratic Optimal Control (LQR), "Practical Example: The Double Integrator".**
> System: mass $m=1$, force $F$, position $z$. States: $x_1=z$ (position), $x_2=\dot{z}$ (velocity).
>
> ```math
> A = \begin{bmatrix} 0 & 1 \\ 0 & 0 \end{bmatrix}, \quad B = \begin{bmatrix} 0 \\ 1 \end{bmatrix}
> ```

The ball is the same system with the force replaced by $K\theta$.

### 4.4 Interpretation

Two poles at $s = 0$ mean the ball never returns to any point by itself. With the plate level, the ball keeps its velocity: if that velocity is not zero, the position grows linearly without bound. A double pole at the origin is therefore unstable (a simple pole on the imaginary axis would be marginally stable). All the stability has to come from the controller. This also means that the plant already has two integrators, which will matter in step 2: tracking a constant reference needs no integral action.

### 4.5 Numbers

| | Value | Source |
|---|---|---|
| $g$ | 9810 mm/s² | constant |
| current ball | 14 mm, hollow, plastic | 2 December run |
| $c$ | 2/3 | **ASSUMPTION**: thin wall, thickness not measured |
| $K$ (hollow) | 5886 mm/s² per rad = **102.7 mm/s² per degree** | computed |
| $K$ (solid, for comparison) | 122.3 mm/s² per degree (+19%) | computed |

*Example.* A tilt of 2° gives an acceleration of 205 mm/s², and the ball covers 100 mm in 0.99 s. The choice of a hollow ball is decision D3: the wall thickness is unknown, and $K$ must be updated when the final ball is chosen.

### 4.6 Verification

In Simulink the chain tilt → gain $K$ → integrator (velocity) → integrator (position), driven by a 2° step, coincides with the closed-form motion $x = \tfrac12 K\theta t^2$. The script's `assert` passed (MATLAB R2026a, 6 December).

![Simulink model of the ball on the tilted plate](figures/diag_step1_model.png)

**Figure 1 —** Simulink model of step 1. A step of plate tilt theta enters the gain K; two integrators give the velocity v and the position x, which go to a scope and to the workspace. The plant is the gain and the two integrators.

![Ball position after a 2 degree tilt, Simulink against the closed-form formula](figures/fig01_step1_ball_on_tilted_plate.png)

**Figure 2 —** Position of the ball after the plate is tilted by 2° and the ball is released from rest. The Simulink chain (solid) and the closed-form motion $\tfrac12 K\theta t^2$ (dashed) overlap exactly, which validates the double-integrator model; the ball reaches about 103 mm at $t = 1$ s (read from the plot).

### 4.7 What was deliberately left out (decision D2)

A first version of step 1 included the height of the ball above the pivot axis of the plate: when the plate tilts, the ball also moves slightly sideways. In that version the ball and plate motion departed from $\ddot x = K\theta$ by less than 3%. It was discarded because it complicated the model without changing the gains.

**Recap**

- Tilt gives acceleration, not position: the plant is a double integrator, $G(s) = K/s^2$.
- $K = g/(1+c)$ comes from pure rolling; hollow ball (assumption) gives 102.7 mm/s² per degree.
- The plate level means the ball stays put: the stability must come from the controller.

## 5. Step 2 — PID without delay

Script `passo2_pid.m`, Simulink model `modello_passo2.slx`. In this step the camera and the servos are ideal: no delay, no filter, no limits. The aim is to understand what P, I and D each do and to derive formulas for the gains. Delay enters in step 3.

### 5.1 Intuition

Think of the ball as a mass with no friction. The P term is a spring tied between the ball and the target: if the ball is displaced, the spring pulls it back. A mass on a spring with no friction oscillates forever. The D term is a damper that opposes the velocity: it is what makes the oscillation die out. The I term is a slow memory: it adds a little more tilt for as long as the ball is off target, and it stops adding only when the error is exactly zero. It is needed because the plate is never perfectly level.

### 5.2 Physics: the plate that is not level

If the plate is tilted by $\varepsilon$ when the command is zero, that tilt acts like a constant push on the ball, added to the commanded tilt. It is a disturbance on the *input* of the plant (the disturbance called $d_1$ in lecture 04 of DiCTAr):

```math
\ddot x = K_g(\theta + \varepsilon), \qquad K_g = 102.7\ \text{mm/s}^2\ \text{per degree}
```

At rest the acceleration must be zero, so $\theta = -\varepsilon$: the controller has to *hold* a nonzero command just to keep the ball still.

### 5.3 Mathematics: the closed loop

The control law is that of the code, in continuous time (the filter and the sampling come in step 3):

```math
\theta = k_p\,e + k_i\!\int e\,dt - k_d\,v, \qquad e = r - x
```

The integral of the error becomes a third state $\xi$ with $\dot\xi = e$ (augmented state, as in the LQR with integral action of lecture 07). With $\mathbf z = [x;\ v;\ \xi]$ and inputs $[r;\ \varepsilon]$:

```math
\dot{\mathbf z} = \begin{bmatrix}0 & 1 & 0\\ -K_g k_p & -K_g k_d & K_g k_i\\ -1 & 0 & 0\end{bmatrix} \mathbf z + \begin{bmatrix}0 & 0\\ K_g k_p & K_g\\ 1 & 0\end{bmatrix}\begin{bmatrix}r\\ \varepsilon\end{bmatrix}, \qquad x = \begin{bmatrix}1 & 0 & 0\end{bmatrix}\mathbf z
```

The characteristic polynomial (the eigenvalues of the matrix above, equivalently the denominator of every transfer function of the loop) is

```math
\boxed{\ s^3 + K_g k_d\,s^2 + K_g k_p\,s + K_g k_i = 0\ }
```

The loop is stable if and only if all its roots have negative real part. The reference-to-position transfer function is $W(s) = \dfrac{K_g(k_p s + k_i)}{s^3 + K_g k_d s^2 + K_g k_p s + K_g k_i}$, and the off-level-plate-to-position one is $\dfrac{K_g\ s}{s^3 + K_g k_d s^2 + K_g k_p s + K_g k_i}$ (computed here from the same state equations).

### 5.4 Role of P, I and D

**P only** ($k_i = k_d = 0$). The polynomial reduces to $s^2 + K_g k_p = 0$, so $s = \pm j\sqrt{K_g k_p}$: purely imaginary poles. The ball oscillates around the reference forever. This is the frictionless mass on a spring. For $k_p$ = 0.08 the angular frequency is 2.87 rad/s, a period of about 2.2 s (computed), which is what the first panel of Figure 4 shows. In the simulation the ball swings between 0 and 40 mm around the target of 20 mm, without damping.

**PD** ($k_i = 0$). The polynomial becomes $s^2 + K_g k_d s + K_g k_p$, the second-order prototype of lecture 06, with

```math
\omega_n = \sqrt{K_g k_p}, \qquad \zeta = \dfrac{K_g k_d}{2\omega_n}
```

$k_p$ fixes the *speed* (the natural frequency), $k_d$ the *damping*. **The D term is indispensable.**

**I.** With the plate off level by $\varepsilon$, in steady state $\ddot x = 0$, so $\theta = -\varepsilon$. The PD can only reach that command through an error:

```math
e_\infty = -\dfrac{\varepsilon}{k_p}
```

Example: $\varepsilon = 0.5^\circ$ (an example value; the real residual is not measured) and $k_p = 0.08$ °/mm give 6.25 mm. The integral drives the error to zero.

> **Course notes — Digital Control Techniques & Architecture (DiCTAr), Lecture 04 – Analysis of 1-DOF Digital Control Systems, "Input-disturbance rejection ($d_1$)".**
> Here only the number of poles at $z=1$ present in the controller $C(z)$ matters; call it $l_2$. If the controller has an integral action ($l_2 \ge 1$), it can cancel a step disturbance ($h=0$) on the plant input (e.g. compensating a constant weight force).

So **the I term serves for the residual trim, not for following the reference**: the plant already has two integrators, so it tracks a constant reference by itself. The integrator is needed because the *controller* must contain one to reject a constant disturbance on the *input* (the course makes exactly this point in its worked example of lecture 06).

### 5.5 Pole placement: formulas for the three gains

Intuition: instead of guessing gains, choose where the closed-loop poles should be (a damping, a speed, a slow pole for the integral), and solve for the gains that put them there. The unknowns are three and the polynomial has three coefficients, so the match is exact.

Desired poles: a pair $(\zeta, \omega_n)$ and a real pole $-p$ for the integral:

```math
(s^2 + 2\zeta\omega_n s + \omega_n^2)(s + p) = s^3 + (2\zeta\omega_n + p)\,s^2 + (\omega_n^2 + 2\zeta\omega_n p)\,s + \omega_n^2 p
```

Equating coefficients with the characteristic polynomial:

```math
\boxed{\ k_p = \dfrac{\omega_n^2 + 2\zeta\omega_n p}{K_g}, \qquad k_i = \dfrac{\omega_n^2\,p}{K_g}, \qquad k_d = \dfrac{2\zeta\omega_n + p}{K_g}\ }
```

*Course convention vs. this report.* The course writes pole placement in the $z$ domain, through the Diophantine equation $(z-1)^l A'(z)R'(z) + B(z)S(z) = A_m(z)$, and obtains $A_m(z)$ from the specifications through $z = e^{sT}$. Here the same principle (match the closed-loop polynomial to a desired one) is applied directly to the continuous-time polynomial, which is its continuous analogue. The notes do not contain this $s$-domain formula for a PID.

**Choices of the example design** (D6, provisional; the final values come from step 3):

- $\zeta = 0.7$: overshoot of the prototype $\hat S = e^{-\pi\zeta/\sqrt{1-\zeta^2}} \approx 4.6$% (formula of lecture 06).
- $\omega_n = 3$ rad/s, similar to the PD of the 2 December run. Settling to 2% in about $4/(\zeta\omega_n) \approx 1.9$ s (the course: $t_{s,\alpha} \approx \ln(100/\alpha)/(\zeta\omega_n)$, about 3 in the numerator for 5% and about 4 for 2%). The maximum value will be limited by the delay.
- $p = \zeta\omega_n/4 \approx 0.52$ rad/s: an integral slower than the pair, so it removes the offset (in about $4/p \approx 7.6$ s) without disturbing the transient.

Result: $k_p = 0.109$ °/mm, $k_i = 0.046$ °/(mm·s), $k_d = 0.046$ °/(mm/s).

### 5.6 Gains tried so far, without delay

| Gains $k_p$ / $k_i$ / $k_d$ | $\omega_n$ of the PD [rad/s] | $\zeta$ of the PD | Closed-loop poles | Error with $\varepsilon = 0.5^\circ$ (without I) |
|---|---|---|---|---|
| 0.18 / 0.01 / 0.12 (2 Dec run) | 4.30 | 1.43 | −10.6; −1.68; −0.058 | 2.8 mm |
| 0.08 / 0 / 0.07 (e0r2, "least bad") | 2.87 | 1.25 | −5.77; −1.43 | 6.25 mm |
| 0.08 / 0 / 0.10 (e0r2, camera at 50 ms) | 2.87 | 1.79 | −9.4; −0.87 | 6.25 mm |

(With $k_i = 0$ the cubic has an extra pole at $s = 0$: it is the unused integrator state and is not listed.)

**Without delay all three are stable, and in fact overdamped ($\zeta \gt  1$).** The loss of the ball in the 2 December run therefore does not come from the gains alone: it needs the delay (step 3).

With $k_i = 0.01$ the pole of the integral is at −0.058 rad/s: it corrects an offset in about $4/0.058 \approx 70$ s, which in practice means it does nothing during a run.

### 5.7 Results in Simulink

Reference step of 20 mm at $t$ = 0.5 s, ball at rest at $x = 0$, solver ode4 with a step of 1 ms, 15 s.

| Case | Peak | Final error | Maximum tilt |
|---|---|---|---|
| P only ($k_p$ 0.08) | 40.0 mm | oscillates | 1.60° |
| PD 0.08 / 0.07, plate 0.5° off level | 26.2 mm | **6.25 mm** = $\varepsilon/k_p$ | 1.05° |
| PID from the poles, plate 0.5° off level | 27.3 mm | **0.01 mm** | 1.58° |

All tilts stay under the ±6° firmware limit, so the linear model holds.

![Simulink model of the closed loop without delay](figures/diag_step2_model.png)

**Figure 3 —** Closed loop of the ideal ball (no delay) with the PID of the control code. The error between reference r and position x feeds the proportional gain and the integral; the derivative acts on the measured velocity v, not on the error. A constant "plate off level" is added to the commanded tilt before the gain Kg.

![Responses of P, PD and PID without delay](figures/fig02_step2_pid_no_delay.png)

**Figure 4 —** Response of the ball to a 20 mm reference step at $t = 0.5$ s, without delay. P alone gives an undamped oscillation; a PD settles but stops 6.25 mm away from the reference when the plate is 0.5° off level; the PID from the pole placement removes the offset but overshoots to 27.3 mm.

### 5.8 The PID overshoots more than the prototype

The overshoot of the PID design is 36%, against 4.6% for the prototype. There are two causes.

- **The zero of the PI.** The transfer function from the reference, $W(s) = \dfrac{K_g(k_p s + k_i)}{s^3 + \dots}$, has a zero at $-k_i/k_p = -0.42$ rad/s, slower than the dominant pair. Computed on $W(s)$ alone, without the offset, the overshoot is already 21%: the PI zero ($-0.42$ rad/s) and the slow real pole ($-0.52$ rad/s) almost cancel, but the small residue is a slow component that the integral must unwind above the target. The sensitivity to the integral pole is: 15% for $p = 0.26$, 21% for 0.52, 28% for 1.05, 33% for 2.1 rad/s. Intuition: during the rise the integral accumulates positive error; to unwind it the ball must spend some time above the target.
- **The offset.** In the simulated case the 0.5° offset already pushes the ball before the step.

> **Course notes — Digital Control Techniques & Architecture (DiCTAr), Lecture 06 – Transient Requirements and Choice of the Sampling Time, worked example.**
> (MATLAB comment:) In the slides, the first simulation shows an overshoot of 11.89% ( > 10%). This often happens because the pole-parameter map is based on a pure continuous 2nd-order model, without additional zeros. [...] The first design (blue/black line in the plots) slightly violates the overshoot because of the controller zero and of the discretisation.

This is a known effect of integral action. In the maze the reference is a waypoint that advances, so staying in the corridor matters more than the single step. If needed, the effect is reduced with less I, or by applying the P to the measurement instead of the error (a change in `src/control.py`). It was left to step 3.

### 5.9 Verifications (MATLAB R2026a, 6 December)

- The eigenvalues of the closed-loop matrix coincide with the roots of the characteristic polynomial.
- The pole-placement formulas give exactly the desired poles.
- The Simulink model coincides with `lsim` of the state-space model within 0.02 mm. The residual of about 0.01 mm scales with the integration step (1 ms gives $9.6\cdot 10^{-3}$ mm, 0.1 ms gives $9.6\cdot 10^{-4}$ mm): it comes from the step falling inside an ode4 step, not from a model error.
- The PD stops at $\varepsilon/k_p$; the PID reaches zero error.

**Recap**

- Closed loop: $s^3 + K_g k_d s^2 + K_g k_p s + K_g k_i = 0$. P sets the speed, D the damping, I removes the offset from an off-level plate.
- P alone oscillates forever; the D term is indispensable.
- Pole placement gives $k_p$, $k_i$, $k_d$ directly from $(\zeta, \omega_n, p)$.
- Without delay all gains tried are stable and overdamped. The 2 December failure must come from the delay.

## 6. Step 3 — Delay and sampling

Script `passo3_ritardo.m`, Simulink model `modello_passo3.slx`. This step answers the question left open by step 2: how much delay is there, what does it do to the PID, and which gains survive it.

### 6.1 Intuition: why delay breaks a PD

The D term works as a brake only if it reacts to what the ball is doing *now*. With a delay $L$, the controller brakes a ball that is no longer where it saw it: it pushes when it should already be pulling. The oscillation that the damper was supposed to kill is instead fed. The larger the gains, the harder the wrong push, so for each delay there is a maximum gain beyond which the loop is unstable. Halving the delay lets the gains grow a lot.

In frequency terms *(external practice, classical frequency-domain reasoning; not needed for the numbers below, which use the exact discrete model)*: a pure delay does not change the magnitude of the loop gain, but it adds a phase lag $\omega L$ that grows with frequency. The double integrator already contributes $-180^\circ$; the D term of the PD gives a phase lead; the delay eats that lead (so does the filter of section 3.2, whose lag is about 56 ms). The loop is stable only if the lead left at the crossover frequency is positive, and that limits how high the crossover frequency, and hence the gain, can be. The course shows the same mechanism in a simpler loop.

> **Course notes — Three-phase Rectifiers and Inverters (UPM), lecture "Inverter: Performance and Fundamental Limits of Control" (Part V), "Effect of delays".**
> For a loop with delay $T_d$: $RG(s) = \dfrac{\omega_{BW}}{s}e^{-sT_d}$. The slides derive the phase margin $PM = \dfrac{\pi}{2} - \omega_{BW}T_d$.

That loop is a single integrator with a delay, not our double integrator with a PD, so it is an analogy, not the same formula: the larger the bandwidth and the delay, the smaller the margin. *The notion of "delay margin" is not in the course notes.* In this report the column "tolerates up to" is the largest total loop delay $L_{max}$ for which the closed loop is still stable. The delay margin in the usual sense is the extra delay that can still be added to the actual one, $L_{max} - L$: for the proposed gains $303 - 121 = 182$ ms; for the gains of the 2 December run $54 - 121 = -67$ ms, i.e. they are already unstable.

### 6.2 How much delay: estimate from the 2 December log

**Idea.** The first command of the run is a clean step test. Before arming, the ball is still. The first command moves the roll from 2.0° (trim) to 6.0° in one jump, a step of 4°. After a delay $L$ the ball must start to accelerate uniformly, so its position follows

```math
y = y_0 + \dfrac{a}{2}\,(t - L)^2, \qquad t \text{ measured from the instant the command is written on the serial port}
```

**Method.** The log has, for each frame, the time at which the frame reached the PC and the time at which the command was written. For every candidate $L$ between 0 and 300 ms in steps of 1 ms, the acceleration $a$ is fitted by least squares on the frames between 0.3 s before and 0.40 s after the command (before later commands act), and the $L$ with the smallest residual is kept.

| Quantity | Value | Note |
|---|---|---|
| Command written on the serial port → ball seen moving in the frame that arrived at the PC | **116 ms** | 15 frames, rms residual 0.04 mm; with ±10 ms the residual rises to 0.10 mm, with ±50 ms to 0.4–0.5 mm |
| Acceleration | 359 mm/s² = 3.5° effective out of 4° commanded | Coherent with the hollow ball ($K_g$ of step 1) |
| Processing on the PC (frame → command) | 4.5 ms | team bench log, same run |
| **Loop delay $L$** | **121 ms = 2.5 frames** | Sum of the two lines above |

The residual rises quickly away from the best $L$, so the fit is sharp: the delay is well determined *for this run*.

![Delay estimate from the first command of the 2 Dec run](figures/fig03_step3_delay_estimate.png)

**Figure 5 —** Ball position ($y - y_0$) in the frames received by the PC around the first command of the 2 Dec run, where the roll is stepped from 2° to 6°. The ball follows the parabola $\tfrac a2 (t-L)^2$ starting 116 ms after the command was written to the serial port (dashed line). Adding the 4.5 ms of PC processing gives the loop delay $L$ = 121 ms.

**What is inside the 121 ms:** the camera (exposure, readout, USB, driver), the serial link (an acknowledgement round trip of 4.6 ms, measured in a dedicated serial test with the firmware e0r2 on 28 November, mean 4.60 ms; the column `uart_ack_rtt_ms` of the run log records when the ACK is read, one frame later, and is not the serial latency), the period of the PWM (0 to 20 ms of waiting, depending on when the command arrives) and the ramp of the servo. This log cannot separate them. **Limit:** it is a single test, because the log contains only one arming. The delay must be re-measured on the bench (section 6.9).

**Why 231 ms was used before (revised).** The earlier value, 231 ms, was the *apparent* delay at the **reversals** of the command during the run: the time between the sign change of the command and the sign change of the ball's acceleration. At a reversal the plate must cross the backlash (about 2° peak-to-peak) and the breakaway friction, while the PID command changes slowly, so the ball seems to react very late. This is not the loop delay: the first step above, which starts from rest and moves the plate in one direction only, does not suffer from it.

The first explanation (written in step 3) was that the extra ~110 ms (231 − 121) came from the mechanics. **This was corrected in step 4:** the real reversals of the run average 220 ms (193, 257 and 211 ms), 99 ms above $L$; in the model, a backlash of 2° and a rate-limited servo give reversals at 133–155 ms (mean about 144 ms), which explains about 23 of those 99 ms. About 76 ms remain unexplained, and only the bench can attribute them.

### 6.3 The discrete model

**Intuition.** The camera is the sampler: it looks at the ball once every $T$ = 48 ms. The controller computes one command per frame and keeps it constant until the next frame (zero-order hold, ZOH). The ball itself moves continuously. The delay of 121 ms is $2\cdot 48 + 25$ ms: two whole frames and a fraction.

> **Course notes — Digital Control Techniques & Architecture (DiCTAr), Lecture 03B – Digital Control Architectures and Sampled-Data Systems, "Signal reconstruction and Zero-Order Hold (D/A)".**
> The most common reconstruction method is the zero-order hold (**ZOH**). Its working is intuitively "staircase-like": the device takes the numerical value at the instant $kT$ and keeps the output constant at that value until the next instant $(k+1)T$. [...] The ZOH behaves approximately like a low-pass filter, but it introduces a significant phase delay. This delay is approximately equal to $T/2$. In a control design, this delay erodes the Phase Margin, risking destabilising the system if $T$ is too large.

So the sampling itself already costs about $T/2$ = 24 ms of delay; the loop delay $L$ comes on top.

**The controller in the $z$ domain.** With the three blocks of section 3.2 ($F(z)$, velocity, integral), the control law is $\theta = C_r(z)\ r - C_y(z)\ y$, where $C_r$ acts on the reference and $C_y$ on the measurement:

```math
C_y(z) = \dfrac{\alpha\,\big[k_p T z(z-1) + k_i T^2 z^2 + k_d (z-1)^2\big]}{T\,(z-1)\,(z-\beta)}, \qquad C_r(z) = \dfrac{(k_p + k_i T)\,z - k_p}{z - 1}
```

(Derivation: $\theta = [k_p + k_i \tfrac{Tz}{z-1}]\ r - [k_p + k_i \tfrac{Tz}{z-1} + k_d \tfrac{z-1}{Tz}]\ F(z)\ y$; put everything over the common denominator.) With $k_i = 0$ numerator and denominator of $C_y$ share the factor $(z-1)$, which is cancelled; otherwise a spurious pole would remain at $z = 1$.

**The plant with delay, discretised.** The ball $P(s) = K_g/s^2$ with an input delay $L$ is discretised with `c2d` and the ZOH method (course convention: the step-invariant method $G(z) = (1-z^{-1})\ \mathcal Z\lbrace G(s)/s\rbrace $). The treatment of a delay that is not a multiple of $T$ is not in the course notes.

- A delay of exactly $n$ samples is just $z^{-n}$: $n$ extra poles at $z = 0$.
- A delay of $2.52$ samples is not. The held command changes at the sample instants, but the plant feels it 121 ms later, in the middle of a sample interval. During one interval the plant therefore sees *two* different held commands: the one issued three frames ago and the one issued two frames ago. The exact discretisation adds **3** states that store the last $\lceil L/T\rceil = \lceil 2.52\rceil = 3$ commands (issued 1, 2 and 3 frames ago); in each interval the plant uses two of them (the one from three frames ago for the first 25 ms, the one from two frames ago for the rest), and the newest is still on its way.
- The result is a discrete plant with **5 states** (2 of the ball + 3 of the delay) and poles $[1\ 1\ 0\ 0\ 0]$: two at $z=1$ (the double integrator) and three at the origin. The notes say that a pole at the origin is the fastest possible pole (the error disappears in one step); the conclusion that the delay states are such poles is this study's own.

**Stability.** The closed loop is characterised by $1 + P_d(z)\ C_y(z) = 0$. It is stable if and only if all roots have modulus smaller than 1 (the stability criterion of lecture 04, in $z$). The script computes the largest modulus $\rho$ (spectral radius): stable if $\rho \lt  1$. A check built into the script shows that the roots of this polynomial coincide with the poles of the feedback of the discrete plant and controller.

### 6.4 Stability map: which gains survive which delay

**Intuition.** For each delay, the gains $(k_p, k_d)$ for which the loop is stable form a bounded region, a bay near the origin. Too little $k_d$ gives no damping. Too much $k_p$ makes the loop too fast for the delay. Too much $k_d$ also fails, because the derivative term is a high-frequency gain and, with the delay, it is applied too late. The bay shrinks as the delay grows.

The map is the PD case ($k_i = 0$). For each pair on a grid ($k_p$ from 0 to 0.20 in steps of 0.002, $k_d$ from 0 to 0.15 in steps of 0.002) the script computes $\rho$ and draws the contour $\rho = 1$ for four delays: 100 ms, 121 ms (measured), 150 ms (design) and 231 ms (the apparent delay at reversals).

Maximum stable $k_p$ (PD, with the best $k_d$) against the delay:

| $L$ | 100 ms | 121 ms | 150 ms | 231 ms |
|---|---|---|---|---|
| $k_p$ max [°/mm] | 0.172 | 0.136 | 0.102 | 0.054 |

(Values on a grid of 0.002 in $k_p$ and $k_d$; a finer grid, with a step of 0.0005, gives 0.173, 0.137, 0.103 and 0.0555.)

The allowed gain falls faster than linearly with $L$. A pure-delay rule of thumb says it scales roughly as $1/L^2$; in this sampled loop with a filter the fall is less steep (from 100 to 231 ms, $L^2$ grows by 5.3 while the maximum $k_p$ falls by 3.2, computed from the table). Either way, **latency is worth reducing**: from 231 ms to 121 ms the allowed $k_p$ goes from 0.054 to 0.136.

![Stability regions of the PD in the (kp, kd) plane](figures/fig04_step3_stability_region.png)

**Figure 6 —** Stability boundaries of the PD controller ($k_i = 0$) in the ($k_p$, $k_d$) plane for four loop delays. Gains are stable inside each boundary, toward the origin; the markers show the gain pairs tried so far, drawn on the PD map even when the set has a nonzero $k_i$. The gains of the 2 Dec run lie outside all boundaries; e0r2 is on the 121 ms boundary; the chosen gains stay inside the boundary of 231 ms. The small dashes along $k_p = 0$ are a contour artefact, not data.

### 6.5 Design from transient requirements

**Requirements** (lecture 06 method: requirements on the response, then gains), on a step of 20 mm: **overshoot $S \le 10$%** and **settling to 5% as short as possible**.

**Design delay: 150 ms, not 121 ms.** There is a single measurement; the jitter of the frame period is large (95th percentile of 62.7 ms against a mean of 48.8 ms, over the 1451 frames of the 2 Dec run, without the four start-up rows and the two pauses longer than 1 s); and there is the servo ramp. The 29 ms of margin buys safety against all of this. The design is then verified at 121 ms.

**Method** *(numerical search, not in the course notes; the pole-placement formulas of step 2 cannot be used because they do not include the delay).* On the exact discrete model with $L$ = 150 ms:

1. **PD** ($k_i = 0$): grid search on $k_p$ and $k_d$ (both from 0.005 to 0.12 in steps of 0.0025), keeping the pair with $S \le 10$% and the shortest settling to 5%: $k_p$ = **0.035** °/mm, $k_d$ = **0.0275** °/(mm/s), settling to 5% in 1.15 s.
2. **$k_i$:** bisection (25 iterations) for the largest $k_i$ that still gives $S \le 10$%: $k_i$ = **0.0034** °/(mm·s). The zero of the PI falls at $k_i/k_p \approx 0.10$ rad/s.

Why the largest $k_i$ allowed: $k_i$ sets how fast an off-level plate is recovered, and more of it costs overshoot, so the overshoot limit is the natural stopping point.

### 6.6 Comparison at the measured delay of 121 ms

| Gains ($k_p$ / $k_i$ / $k_d$) | Overshoot | Settling 5% | Plate 0.5° off level | Tolerates up to $L$ = |
|---|---|---|---|---|
| 0.18 / 0.01 / 0.12 (2 Dec run) | **unstable** | — | — | 54 ms |
| 0.08 / 0 / 0.07 (e0r2, "least bad") | 17% | 37.2 s (oscillates) | tends to 6.25 mm (5.9 mm at 30 s, still converging) | 122 ms |
| 0.109 / 0.046 / 0.046 (step 2, no delay) | 58% | 7.0 s | < 2 mm after 3.4 s | 141 ms |
| **0.035 / 0.0034 / 0.0275 (step 3)** | **8%** | **6.0 s** (1.1 s to the 10% band) | < 2 mm after 20.2 s | **303 ms** |

"Tolerates up to $L$": the largest total delay for which all poles of the discrete closed loop (with the fractional-delay model of section 6.3) have modulus smaller than 1, found by bisection on $L$ with a resolution of 1 ms (stability is assumed for all shorter delays).

The "5%" band of a 20 mm step is ±1 mm and the "10%" band is ±2 mm. The ball of the chosen design enters the ±2 mm band after 1.1 s and overshoots by 1.5 mm; from 1.5 s to 6.0 s it sits between 1.4 and 1.0 mm above the target and only then crosses the ±1 mm band: the 6.0 s are the slow decay of that overshoot, set by the small $k_i$.

![Step responses with the measured delay for the four gain sets](figures/fig05_step3_responses_with_delay.png)

**Figure 7 —** Simulink response to a 20 mm step with the measured delay $L$ = 121 ms and the camera sampled every $T$ = 48 ms, for the four gain sets of Figure 6. The gains of the 2 Dec run are unstable, the e0r2 and step-2 gains oscillate for several seconds, and the gains chosen for the delay settle without oscillation. The panel titles round $k_i$ and $k_d$ to three decimals: the chosen set shows 0.003 and 0.028, the true values are 0.0034 and 0.0275.

### 6.7 Simulink check

The Simulink model has the architecture of lecture 03B: ZOH of the camera, discrete controller, Transport Delay, continuous ball. It coincides with the discrete model at the sampling instants within 0.29% of the signal, with ode4 at a step of 0.1 ms. The residual comes from the interpolation of the Transport Delay on the steps of the ZOH and scales with the step: it was 2.9% at 1 ms.

![Simulink model with delay and sampling](figures/diag_step3_model.png)

**Figure 8 —** Model of step 3. The camera is a zero-order hold at $T$, followed by the EMA filter, the discrete velocity and the integral (sum of $e\ T$), and the three gains. The command goes through the transport delay $L$ before reaching the ball (gain $K_g$ and two integrators). The velocity block is labelled "Y(z)/z" by Simulink.

### 6.8 What step 3 says

1. **The 2 December PID is unstable at the measured delay.** Its gains tolerate only 54 ms, against the 121 ms measured. The e0r2 gains are exactly on the limit (122 ms) and oscillate. This is consistent with the loss of the ball in the 2 December run (section 7.3 shows what the model does not reproduce).
2. **The allowed gains are lower:** $k_p$ goes from 0.18 to 0.035 and $k_d$ from 0.12 to 0.0275 (about 5 times), $k_i$ from 0.01 to 0.0034 (about 3 times). The web research on similar projects (section 8) reaches the same order of magnitude with a rough sizing.
3. **Conflict with the mechanics.** With $k_p$ = 0.035, an error of 20 mm commands 0.70°, below the backlash and the breakaway friction (1–2.4°). The linear PID works inside a dead zone: the ball starts only with errors of 30–70 mm, then the integral charges and a limit cycle starts. This had to be confirmed with a model that includes backlash and friction; step 4 does so.
4. **With the delay the integral can only be slow:** 0.5° off level is recovered in about 20 s. The trim must be set well (`roll_trim_deg`, `pitch_trim_deg`). One can also integrate only near the waypoint, as the KIT project does (a ±20 mm zone), but that is a change to `src/control.py`, to be decided.
5. **Levers, in order of benefit over cost** (literature search plus model): remove or compensate backlash and friction, which create the dead zone (step 4); reduce the camera latency with manual exposure, MJPG and more frames per second; close a loop on the plate angle; only after that, a state predictor.

### 6.9 What to measure on the bench

- **Total delay:** `tools/test_step_latency.py` (Krystian, branch `feat/validation-step-latency`) sends a command and measures the time to the first frame with the plate moving, with the ball removed. At least 30 trials, both directions, small steps (1°) and large (4°): the difference between the two shows the weight of the backlash.
- **Camera alone:** `tools/measure_cam_latency.py` (Lorenzo; a stopwatch shown on the screen, which includes the display latency), or an LED driven by the ESP32 inside the camera view.
- **Cross-check:** repeat the analysis of this step on the first command of every new run. The script does it by itself if the log file is changed.

**Recap**

- Delay turns the D term from a brake into a pusher: every delay has a maximum stable gain.
- $L$ = 121 ms (116 ms step response + 4.5 ms processing), from a single run; 231 ms was the apparent delay at reversals.
- The discrete model (ZOH, EMA, fractional delay as extra states) gives the stability maps; the 2 Dec gains tolerate 54 ms and are unstable.
- Gains sized for 150 ms: 0.035 / 0.0034 / 0.0275, tolerating up to 303 ms.

## 7. Step 4 — Saturation, servo and backlash

Script `passo4_nonlineare.m` (F5, about a minute and a half), Simulink model `modello_passo4.slx`. It covers a single axis, y/roll: the axis with the clean step of 2 December and the one that e0r2 reproduced best.

### 7.1 Intuition: why the linear answer is not enough

The gains of step 3 are right for a plant that obeys the command exactly. The real plate does not. Its tilt is limited, the servo moves at a finite speed and ignores tiny commands, and the linkage between servo and plate is loose: a gear train, or a lever that is not tight, has play. When the driving side reverses, it first crosses the gap, and only then touches the driven side. While it crosses the gap, the plate does not move at all.

For a PID with small gains this is serious. With $k_p$ = 0.035, a 20 mm error commands only 0.70°, which is less than the 1° half-gap of a 2° backlash: the servo moves, the plate does not, and the controller pushes against thin air.

> **Course notes — Diseño y control de robots (UPM), Topic 4 – Design: mechanical design and actuation of robots, "Backlash, elasticity and their effect on control".**
> **Backlash:** near the reversal of motion there can be an interval of angle in which the motor side turns before transmitting the movement to the load. [...] A position read on the motor encoder does not always correspond exactly to the angle of the link.

> **Course notes — Diseño y control de robots (UPM), lecture "DCR T3.1 – Friction, electric actuators and flexible joints", "Stiction and Stribeck".**
> Near zero velocity the real behaviour is more complex. The **stiction** describes the force needed to start the motion from rest.

The course also notes (control of constrained systems, lecture 08 topic) that when a saturation is active the system becomes non-linear and the linear analysis (poles, eigenvalues) is no longer valid. *Limit cycles, the interaction of backlash with integral action and the dead zone as a control non-linearity are not in the course notes*; they are explained below from scratch.

### 7.2 What is added to the model of step 3

All blocks are standard Simulink blocks, inserted between the PID and the ball. The delay is split in two parts: $L_{act}$ after the PID and $L_{cam}$ in the camera.

| Block | What it does | Value | Source |
|---|---|---|---|
| Saturation "cut" | limits the command as `src/main.py` does: real roll between −6° and +6°; with a trim of 2° this becomes −6° to +4° relative to the level | −6 / +4° | config |
| Integrator limit | the sum $\sum e\ T$ is clamped | ±25 mm·s | config (`integral_limit`) |
| Transport Delay $L_{act}$ | PC + serial + average wait for the PWM period | 4.5 + 2.3 + 10 = 16.8 ms | measured (PC time, half of the 4.6 ms ACK round trip of the dedicated serial test) / PWM period of 20 ms divided by 2 |
| Servo | runs toward the command at maximum speed $w$; starts only if its error exceeds $d_s$ (a relay) and stops inside the dead band | $w$ = 56 °/s, dead band 0.018° | **ASSUMPTION** from e0r2 (282 °/s of the servo × 0.2 of plate per degree of servo); dead band declared by the manufacturer according to the team (datasheet not found): 1 µs × 1.80° of plate per 100 µs |
| Servo time constant $\tau_s$ | response time of the servo while it moves (first-order lag; the rate limit $w$ is the other row) | 10 ms | **ASSUMPTION** (servo in motion almost instantaneous) |
| Backlash block | the plate follows the servo only at the end of the gap | $b$ = 2° peak-to-peak | measured with a phone |
| Compensation (optional) | adds $\hat b/2$ in the direction the command is going, so the servo jumps the gap | $\hat b$ = 0 or 2° | proposal |
| Transport Delay $L_{cam}$ | camera: exposure → frame at the PC | calibrated | 2 Dec run |

**The servo and the plate, in equations.** Let $\theta_c$ be the command reaching the servo (after $L_{act}$), $s$ the servo angle and $p$ the plate angle.

- Servo: $\dot s = \mathrm{active}\cdot \mathrm{sat}_{\pm w}\big((\theta_c - s)/\tau_s\big)$. The switch "active" turns on when $\lvert\theta_c - s\rvert$ exceeds $d_s$ and off when it falls under the dead band (0.018°). In the baseline, $d_s$ equals the dead band.
- Backlash (play of width $b$): if $s - p \gt  b/2$ then $p = s - b/2$; if $s - p \lt  -b/2$ then $p = s + b/2$; otherwise $p$ does not change. So from rest the servo must travel $b/2$ = 1° before the plate moves, and at a reversal it must travel the whole $b$ = 2° to reach the other edge. The Backlash block of the model starts with the plate in the middle of the gap, so the first move needs $b/2$. A real plate rests against one side of the gap; the dead zone is then 0 on the side where it rests and up to $b/k_p$ = 57 mm (for $k_p$ = 0.035) on the other side. The value $(b/2)/k_p$ = 29 mm used in the text is the centred-gap value.
- Compensation: $\theta_c = \theta + \dfrac{\hat b}{2}\ \mathrm{dir}$, where $\mathrm{dir} = \pm 1$ is the direction of the last significant change of the command (a relay with memory on the frame-to-frame change, thresholds ±0.001°). *Why it works:* if the command is rising, the servo is held $\hat b/2$ above it, so the plate rests on the lower edge of the gap and $p = s - b/2 = \theta$ when $\hat b = b$; if the command is falling, the servo is $\hat b/2$ below it and $p = s + b/2 = \theta$ again. The gap is crossed in advance, at the instant of the reversal.

**Not modelled (decision D2):** the rolling resistance of the ball (0.1°, small against the backlash), the camera noise (0.1 mm), the conditional anti-windup of `control.py` (it only matters in saturation).

![Simulink model with saturation, servo and backlash](figures/diag_step4_model.png)

**Figure 9 —** Non-linear model of step 4 (the image is very wide: open the image to enlarge). Top row: camera delay $L_{cam}$, camera sampling, EMA filter, discrete velocity and the gain kd. Middle: PID with a limited integral, saturation of the command, optional backlash compensation (direction of the command times half of the compensated backlash; the gain block shows "-K-" because Simulink hides the long expression bComp/2), delay $L_{act}$. Bottom: the rate-limited servo with stiction, the plate backlash, and the ball.

### 7.3 Calibration on the 2 December run

The model must reproduce the real run before it is used for predictions. The run is replayed with the gains that were actually used (0.18 / 0.01 / 0.12). The target values from the run (y axis, 1.9 s until the ball is lost) are: first step at 116 ms with an acceleration of 359 mm/s², and command reversals at 193, 257 and 211 ms (mean 220 ms).

**Method.** For each servo speed the camera delay $L_{cam}$ is chosen so that the model's first step also appears at 116 ms. Then the rest of the run is compared.

| Servo $w$ | $L_{cam}$ | Acceleration at the step | Reversals | rms deviation on $y$ (1.9 s) |
|---|---|---|---|---|
| 56 °/s (e0r2) | 61 ms | 302 mm/s² | 133–155 ms | 20.8 mm |
| 40 °/s | 44 ms | 301 mm/s² | 135–154 ms | 18.8 mm |
| 30 °/s | 26 ms | 296 mm/s² | 146–194 ms | 11.0 mm |
| 22 °/s | 2 ms | 285 mm/s² | 195–253 ms | 14.1 mm |
| **real run** | — | **359 mm/s²** | **193–257 ms** | — |

**With these data the camera latency and the servo speed cannot be separated.** A slower servo and a shorter camera delay give the same first step. The 30 °/s servo follows the real trajectory best (rms 11.0 mm); 22 °/s is worse (14.1 mm) and leaves only 2 ms to the camera, which is hardly plausible at about 20 frames per second. For the tests the case **56 °/s with $L_{cam}$ = 61 ms** is kept (decision D11): it puts all of the delay in the pure delay, as in step 3, and it is the most prudent for stability.

![Replay of the 2 Dec run with the non-linear model](figures/fig06_step4_replay_of_dec2_run.png)

**Figure 10 —** Replay of the 2 Dec run (gains 0.18 / 0.01 / 0.12): real frames (circles) against the frames of the model for two servo speeds, each with its camera delay tuned so that the first step starts 116 ms after the command. The model reproduces the first 0.6 s but oscillates less than the real ball and reverses direction earlier. The waypoint is at 38.4 mm.

**What the replay shows.**

- **The model starts well but oscillates less than the real run.** The first 0.6 s coincide. After that the real ball goes further: its first peak is **51.6 mm at 0.78 s** (computed from the log), against about 36 to 39 mm in the model (read from the plot); its minimum is −16.1 mm at 1.47 s. The ball is lost after 1.9 s (40 frames).
- **At the reversals the model reacts 76 ms earlier** than the real run: its reversals are at 133–155 ms (mean about 144 ms), the real ones at 193–257 ms (mean 220 ms).
- **Possible causes, to verify on the bench:** a servo that is slower under load; the maze shifting in the image because the camera uses a fixed homography (up to about 4 mm on the roll); coupling with the x axis.

**The acceleration of the first step.** The real first step gives 359 mm/s², that is 3.5 effective degrees; the model gives 302 mm/s², about 2.9° (computed, 302/102.7). In the model, the 2° backlash eats half a gap (1°) of the 4° step, leaving about 3°. The real plate therefore loses less: the roll backlash is about 1–2° and not 4.6°, which is what the whole roll breakaway band would give if all of it were backlash (4.8° minus 2 × 0.1° of rolling resistance). This reading depends on the hollow-ball assumption: with a solid ball the same 359 mm/s² would correspond to only 2.9 effective degrees (computed, 359/122.3), which would be compatible with the 2° backlash measured with the phone. Both readings are open until the ball is known.

**The roll-servo friction hypothesis (ASSUMPTION).** The team measured the *breakaway band*, the command change needed after a reversal before the plate moves: 4.8° on the roll against 2.2° on the pitch. The pitch band is consistent with the backlash alone (2° + 2 × 0.1° of rolling resistance; this reading is inferred here). If the roll backlash is only 1–2°, the rest of the 4.8° band might be **friction inside the roll servo**: $d_s \approx 4.8 - 2 - 2\cdot 0.1 = 2.6^\circ$. This agrees in order of magnitude with a test of Lorenzo, in which, under a slow ramp, the servo detached only after 150–170 µs of pulse width (about 2.7–3.1° of plate with 1.80° per 100 µs; computed). It is **an assumption**, to be verified first on the bench.

### 7.4 Step of 20 mm for 30 s

The PID is that of step 3 (D10), plus two variants with more integral, found by the same search with a different overshoot limit (≤ 20% and ≤ 30%):

| Design | $k_p$ / $k_i$ / $k_d$ | Linear, 121 ms: overshoot / settling 5% | Plate 0.5° off level: < 2 mm after |
|---|---|---|---|
| $S \le 10$% (step 3) | 0.035 / 0.0034 / 0.0275 | 8% / 6.0 s | 20 s |
| $S \le 20$% | 0.035 / 0.0087 / 0.0275 | 18% / 6.4 s | 8 s |
| $S \le 30$% | 0.035 / 0.0139 / 0.0275 | 28% / 5.1 s | 5 s |

Results with the non-linearities (servo 56 °/s, $L_{cam}$ 61 ms). "Overshoot" is the peak above the 20 mm target; "enters ±2 mm after" is the time from which the ball stays within ±2 mm; the last two columns look at the last 10 s.

| Configuration | Design | Overshoot (peak above 20 mm; 1.7 mm = 8.5% of the step) | Enters ±2 mm after | Last 10 s: peak-to-peak (period) | Mean error |
|---|---|---|---|---|---|
| **Backlash 2°, as today** | $S \le 10$% | 0.0 mm | never: the plate does not move | 0.0 mm | −20.0 mm |
| | $S \le 20$% | 0.0 mm | never: the plate does not move | 0.0 mm | −20.0 mm |
| | $S \le 30$% | 34.8 mm | never | **limit cycle 67.1 mm (3.6 s)** | −0.3 mm |
| **Backlash 2° compensated in the software** | $S \le 10$% | 1.7 mm | **1.1 s** | 1.1 mm (3.8 s) | +0.2 mm |
| | $S \le 20$% | 3.6 mm | 3.6 s | 1.1 mm (3.8 s) | +0.1 mm |
| | $S \le 30$% | 5.5 mm | 3.8 s | 1.2 mm (3.6 s) | +0.0 mm |
| No backlash | $S \le 10$% | 1.6 mm | 1.0 s | 1.1 mm (3.8 s) | +0.1 mm |
| | $S \le 20$% | 3.5 mm | 3.6 s | 1.1 mm (3.8 s) | +0.0 mm |
| | $S \le 30$% | 5.4 mm | 3.7 s | 1.1 mm (3.6 s) | +0.0 mm |
| Compensated, camera + 76 ms | $S \le 10$% | 2.7 mm | 1.6 s | 1.2 mm (2.9 s) | +0.2 mm |
| | $S \le 20$% | 4.7 mm | 4.0 s | 1.1 mm (2.9 s) | +0.0 mm |
| | $S \le 30$% | 6.8 mm | 4.0 s | 1.2 mm (3.0 s) | +0.1 mm |
| Compensated + friction of the roll servo (**ASSUMPTION**) | all | 0.0 mm | never: the servo does not start | 0.0 mm | −20.0 mm |

![Step response of 20 mm with saturation, servo and backlash](figures/fig07_step4_step20mm_nonlinear.png)

**Figure 11 —** 30 s response to a 20 mm step with saturation, a rate-limited servo and plate backlash, for the step-3 gains ($S \le 10$%) and two variants with more integral ($S \le 20$%, $S \le 30$%), under five configurations. With the 2° backlash as it is today the plate does not move for the first two designs (the two flat curves overlap at 0 mm) and limit-cycles for the third (clipped by the y axis); compensating the backlash in the software brings the response close to the backlash-free case, unless the roll servo has friction (the stiction value is an assumption, not measured).

### 7.5 What step 4 says

**1. With a backlash of 2° the PID of step 3 does not work.** For a plate that starts in the middle of the gap, as in the model, the plate moves only when the servo exceeds half the gap, 1°, that is for errors above the **dead zone** $(b/2)/k_p$:

```math
\text{dead zone} = \dfrac{b/2}{k_p} = \dfrac{1^\circ}{0.035\ ^\circ/\text{mm}} \approx 29\ \text{mm} \qquad (\text{and } 12.5\ \text{mm with } k_p = 0.08)
```

The integral does not help, because `integral_limit` = 25 mm·s stops it at $k_i \cdot 25$ = 0.085° for the step-3 design (0.218° and 0.348° for the other two). A consistency check, computed here: at a 20 mm error the proportional term gives 0.70°, so the command reaches 0.70 + 0.085 = 0.785° for $S \le 10$% and 0.70 + 0.218 = 0.918° for $S \le 20$%, both under the 1° needed: the plate stays still, as simulated. For $S \le 30$% it reaches 0.70 + 0.348 = 1.048°, just over 1°: the plate starts, as simulated.

When the plate does start (the $S \le 30$% design), the typical **limit cycle** of backlash plus integral appears: 67 mm peak-to-peak with a period of 3.6 s. *(Mechanism, not in the course notes.)* The integral keeps charging while the plate sits inside the gap; when the command finally exceeds the gap the plate jumps by a finite angle, the ball accelerates more than the PID intended and overshoots, and the integral must then discharge and cross the gap again on the other side. The oscillation sustains itself with an amplitude and a period set by the non-linearity, not by the linear poles.

**2. Compensating the backlash in the software gives almost the behaviour without backlash.** The command adds $\pm \hat b/2$ in the direction in which it is going. With $\hat b = b$ the ball enters ±2 mm in 1.1 s and a residual oscillation of 1.1 mm peak-to-peak remains, caused by the dead band of the servo (about 0.018° of plate; at $k_p$ = 0.035 that is about 0.5 mm of error, computed). It also holds with 76 ms of extra delay (1.6 s). In the model the compensation is perfect ($\hat b = b$). On the bench it needs the backlash measured per axis and a hysteresis on the direction; otherwise camera noise makes the servo jump back and forth by a full gap at every sign change. What happens when $\hat b \neq b$ was not studied.

**3. Settling time.** The 6 s "to 5%" of step 3 is the slow decay of a 1.5 mm overshoot (the error stays between 1.4 and 1.0 mm); within ±2 mm the ball is there in **1.1 s**. The $S \le 20$% and $S \le 30$% designs take 3.6–3.8 s only because their overshoot (3.6 and 5.5 mm) takes the ball out of the ±2 mm band; their rise is as fast as that of the first design (in the linear model the ball crosses the target after 1.25, 1.15 and 1.10 s). More integral only shortens the recovery of an off-level plate: 20 → 8 → 5 s. The choice between $S \le 10$% and $S \le 20$% therefore depends on how well the trim is set (decision D14).

**4. If the friction of the roll servo is real ($d_s \approx 2.6^\circ$), no small correction gets through,** not even with the backlash compensated: a 20 mm error commands 0.70°, far below 2.6° (the last row of the table). This is the first thing to verify on the bench.

**Recap**

- Linear gains are not enough: a plate with backlash $b$ ignores commands below $b/2$, i.e. errors below $(b/2)/k_p$ = 29 mm.
- Backlash plus integral gives a limit cycle (67 mm peak-to-peak); the integral clamp (25 mm·s) limits the integral to 0.085° and so cannot break through the dead zone.
- Compensating $\pm\hat b/2$ in the direction of the command brings the system back to the backlash-free behaviour (±2 mm in 1.1 s).
- Open: 76 ms of unexplained delay at reversals; camera and servo not separable; possible servo friction of 2.6°.

## 8. What similar projects do

A web search on 6 December 2026 looked at ball-on-plate and ball-in-maze projects. The findings below come from that search only and were not re-verified against the original sources; the projects are named without links. Each fact is tagged **measured** (measured in the source), **declared** (stated without measurement) or **deduced** (computed or inferred by the search, not in the source). The search was run assuming the old delay of 231 ms; the study later found 121 ms.

**Common pattern** (deduced). Loops at 25–60 Hz with cameras at 30–60 frames per second; heavy filtering on the derivative; a small or zero integral; very often a dead zone or a saturation on the integral; and almost always an inner loop on the plate angle (encoders, markers seen by the camera, an IMU). Our servos run open loop on the angle. Hobby projects publish gains without units, so the gains do not transfer; the structure does.

**Closest to ours.**

- **Chalmers (2014 thesis, maze with two stepper motors, industrial camera at 60 Hz, control at 25 Hz).** Dead time of 0.1 s from the command to the camera seeing the plate move, measured with a 4° step (measured; similar in size to our 116 ms). PD with a filter (lead), crossover 4.5 rad/s, phase margin 65°, integral negligible. Measured acceleration 0.47 m/s² against 0.49 m/s² calculated at 4°. They kept the setpoint moving even when the ball was still, so that the error and the tilt grow until the ball breaks away from static friction, and a sheet of plexiglass over the board removed one of the main disturbances (a paint on the ball had made it sticky and irregular).
- **ETH (2024, non-linear model-predictive control of a maze, camera at 55 Hz).** A Kalman filter estimates the ball and also the plate angles, seen through markers at the corners; a disturbance observer plus a feed-forward map of angle offsets built in three passes. Declared better than classical controllers. The authors cite the slip and delay of cords and springs in the transmission.
- **KIT (Kastner et al., 1 m² plate, joint encoders, 40 ms sampling period).** Cascade, LQR and PI on state feedback, with a dead zone of ±20 mm on the integral to cope with stiction. State feedback gave the shortest settling; the PI was slower and oscillatory because of stiction.
- **Linköping (2016, labyrinth with two standard RC servos).** Kalman filter with the servo modelled as a second-order system; a learning controller beat the PID in all scenarios; the PID oscillated near the edges.
- **Cornell projects (2019 touchscreen with two MG995 servos; 2025 webcam at 30 Hz).** PID with a pivot "slop"; an EMA on the coordinates and clamps on error, integral and derivative; an oscillation at rest caused by pixel rounding entering the derivative. In 2019 the servo is said to respond only to PWM changes of about 100 µs (declared), the same order as the 150–170 µs of the breakaway test of the team.
- **A student project (ITBA) with a USB webcam and two MG90S servos:** a discrete PID with a five-sample moving average on the derivative, a dead zone and a saturation on the integral; variable camera latency named as a source of noise.

**Compensating the delay.**

- **State prediction** (CTU Prague, ball in a double hoop, Raspberry Pi camera at 50 Hz). Latency measured at about 40 ms, two control periods. Each period an extended Kalman filter estimates the state two steps back, then propagates it forward with the model and the commands already sent, and a LQR acts on the prediction. This is the cleanest measured compensation found.
- **Smith predictor** (PUCP 2017, abstract only). In simulation the delay raises the tracking error and the Smith predictor reduces it; on the real system friction, spring oscillation and unmodelled dynamics degrade the result a lot. For integrating plants such as ours the literature says the conventional Smith predictor works poorly with large dead time and needs modified versions; a state predictor plus state feedback is simpler and reuses the filter needed anyway for the velocity (deduced).
- **Prediction is not a cure for a large delay.** A BSc thesis (TU Delft, 2025, pan-tilt tracking of a falling ball) predicted 8 frames (about 160 ms) ahead with an extended Kalman filter and still did not centre the target.

**Reducing the delay at the source.**

- Webcam latency, with the laptop display included: median 78 ms for a PS Eye and 112 ms for a Logitech C930e at 30 fps (measured, LigerBots); about 40 ms for the CTU camera (measured). No instrumented comparison of the two Windows capture backends (DirectShow and Media Foundation) was found.
- Automatic exposure lowers the frame rate and so raises the latency (LigerBots, Kinovea). Our camera runs at about 20 fps (T = 48 ms) instead of 30; this is the symptom described there, to be checked by comparing the requested and the real frame rate, with manual exposure and strong light.
- A frame buffer in the capture library makes the delay grow if frames are read more slowly than the camera produces them; the common fix is a thread that grabs continuously and keeps only the latest frame.

**How to measure the latency** (practice from these sources). A LED and a phototransistor read by a microcontroller (a published setup claims 0.5 ms accuracy, display included); a step test of the actuator with a marker on the plate seen by the camera (Chalmers: command to first visible motion, which is what step 3 did on the log); an on-screen stopwatch. Rules: at least 30 repetitions; report the median and the minimum and maximum, not only the mean; fix exposure and frame rate; log the real loop period.

**How this study relates.** The search's rough sizing (a PD with lead, assuming delays of 100, 150 and 231 ms) gave $k_p$ of 0.060, 0.027 and 0.011 °/mm (deduced). The design of step 3 for 150 ms, $k_p$ = 0.035, is of the same order as the 150 ms row. The search also found no loop-latency measurement in any hobby project, and no experimental comparison between a steel ball and a hollow one. The manufacturer datasheet of the MG945 was not found: retailers list a dead band of 1–5 µs and the values conflict, so the 1 µs of the model is a declared value, not a verified one.

## 9. Decisions log

All decisions are of 6 December. "Proposal" means it still has to be confirmed (by the team or, where stated, by Enrico).

| # | Decision | Reason | Status / who |
|---|---|---|---|
| D1 | Step by step with MATLAB and Simulink as in DiCTAr, with a written record of every step | To understand, to trace back to the theory, to reuse | Enrico |
| D2 | Minimal model: $\ddot x = K\theta$ per axis; no height above the axis, no centrifugal terms | The aim is to size the PID; the detailed version confused without changing the gains | Enrico |
| D3 | Hollow ball as a thin shell ($K = \tfrac35 g$) | Wall thickness not measured; $K$ is updated with the final ball | **ASSUMPTION** |
| D4 | From step 2 the angle is in degrees ($K_g$ = 102.7 mm/s² per degree) | The gains come out already in the units of `src/control.py` | technical choice |
| D5 | D on the measured velocity, as in `src/control.py` | The model must reproduce the code that runs on the bench | technical choice |
| D6 | Example design $\zeta = 0.7$, $\omega_n = 3$ rad/s, $p = \zeta\omega_n/4$ | Provisional; **superseded by D10** (with the delay these gains oscillate) | proposal, superseded |
| D7 | One step per subfolder (`passo1/`, `passo2/`, …); each script regenerates its Simulink model at every F5 | Reorganisation by Enrico; regenerating avoids conflicts with old models left in memory | Enrico + correction |
| D8 | Loop delay $L$ = 121 ms, from the first command of the 2 Dec run (a step from rest) | The earlier 231 ms was the apparent delay at reversals, inflated by backlash and friction | measured (1 trial), to be re-measured; the explanation of 231 ms is corrected in step 4 |
| D9 | Design for $L$ = 150 ms, verification at 121 ms | A single measurement; frame jitter and the servo ramp | proposal, to be confirmed |
| D10 | Requirements: overshoot ≤ 10%, minimum settling to 5%; $k_i$ the largest that meets them → $k_p$ = 0.035, $k_i$ = 0.0034, $k_d$ = 0.0275 | Synthesis from transient requirements (lecture 06) with the discrete model with delay | proposal; in step 4 it works **only with the backlash compensated or removed** |
| D11 | Step 4 calibrated with a servo of 56 °/s and $L_{cam}$ = 61 ms | Camera latency and servo speed cannot be separated with the 2 Dec run; this case puts all the delay in the pure delay, the most prudent | proposal, to be re-measured on the bench |
| D12 | Backlash as a 2° Backlash block, servo friction as a Relay, servo dead band of 1 µs (declared, not verified) | Standard blocks, measured or declared parameters; the friction of the roll servo ($d_s$ = 2.6°) stays an **ASSUMPTION** | technical choice |
| D13 | Compensate the backlash in the software ($\pm \hat b/2$ in the direction of the command, with hysteresis) | In simulation it brings the PID back to the behaviour without backlash; a few lines | proposal, to be agreed with the team |
| D14 | Overshoot: $S \le 10$% until the residual trim is measured; $S \le 20$% if the plate stays off level | More integral only speeds the recovery of the trim; the rise is the same (the ±2 mm entry time is longer only because the overshoot leaves the band) | proposal, Enrico decides after the bench |

## 10. Conclusions and next steps

### 10.1 Conclusions

The failure of the 2 December run is consistent with the delay: with 121 ms of loop delay the gains of that run are unstable (they tolerate 54 ms), while without delay they are stable. The delay is therefore sufficient to explain the loss of the ball. The study does not exclude that backlash plus integral (section 7.5) also contributed: the non-linear replay reproduces neither the real oscillation amplitude (peak 36–39 mm against 51.6 mm) nor the reversal times (76 ms earlier). Gains sized for the delay are lower: kp and kd by about a factor 5 and ki by about 3 (0.035 / 0.0034 / 0.0275). With those gains the plate backlash is the real obstacle (dead zone of 29 mm), and in simulation compensating the backlash in the software removes it. The model replaces e0r2 for PID sizing. Everything here is simulation, calibrated on one run; the bench decides.

### 10.2 Bench tests, in this order

Krystian for the testing, Enrico for the hardware.

1. **Friction of the roll servo.** A slow ramp of the roll command, 0.1° at a time, with a phone on the plate measuring the tilt. If the plate moves in jumps of 2–3°, the hypothesis ($d_s \approx 2.6^\circ$) is true. Possible remedies, to be evaluated: a joint and rods with less friction, a different servo, or a "kick" that overcomes the friction.
2. **Backlash per axis,** roll and pitch separately and in both directions, with the phone on the plate.
3. **Total loop delay** with `tools/test_step_latency.py`: at least 30 trials, steps of 1° and 4°, both directions. It also helps to understand the 76 ms missing at reversals.
4. **Camera-only latency** with `tools/measure_cam_latency.py` or an LED in the frame, after the camera is read in its own thread (`ThreadedCamera`).

### 10.3 Code and design points to discuss

1. **Starting gains of milestone M3.** The current plan says 0.08 / 0 / 0.07, which sits on the stability limit (122 ms). Should M3 start with the proposed gains plus backlash compensation?
2. **Backlash compensation in the code** (Lorenzo owns `src/` and `config/`). It needs a measured backlash per axis in the configuration file, as a new additive field (existing configurations stay valid); it needs hysteresis on the direction, otherwise camera noise makes the servo chatter; it is a few lines.
3. **Integral settings.** Keep `integral_limit` = 25 mm·s? Integrate only near the waypoint (about ±20 mm, as other projects do)?
4. **Overshoot target.** ≤ 10% (the ball is inside ±2 mm from 1.1 s on) or ≤ 20% (faster recovery of the trim). Decide after the trim is measured.
5. **Camera latency.** Every millisecond less allows a higher gain (maximum stable $k_p$: 0.172 at 100 ms, 0.136 at 121 ms, 0.102 at 150 ms, 0.054 at 231 ms). Options: manual exposure, MJPG, more frames per second, always using the latest frame.
6. **Static homography** (for Lorenzo). When the plate tilts, the maze shifts in the image by up to about 4 mm on the roll and 8 mm on the pitch at 6° (estimate), while the waypoints stay fixed. Does it matter for path following?
7. **Reference model.** Keep this MATLAB model (the planned "e0r3") as the reference for Delivery 3 and the oral presentation?

### 10.4 Open questions

- How much of the 121 ms is camera and how much is servo and linkage?
- Where do the 76 ms of delay at reversals come from?
- Does the roll servo have friction of about 2.6°, and is the roll backlash 1–2° or 2°?
- Is the ball solid or hollow, and with what wall thickness?
- What is the residual trim of the plate on each axis (the 0.5° used here is only an example)?
- How much does the static homography matter?

## 11. Limitations and assumptions

- **Simulation only.** Nothing was measured on the bench on 6 December. The only measured data are from the 2 December run.
- **Delay from one run.** $L$ = 121 ms comes from the single arming in the log (**ASSUMPTION** that it is representative); the frame jitter (95th percentile of 62.7 ms against a mean of 48.8 ms) is not modelled; the design uses 150 ms for margin.
- **Camera latency and servo speed are not separable** with the available data; the servo speed (56 °/s, from e0r2) and the servo time constant (10 ms) are **ASSUMPTIONS**.
- **Hollow ball** with a thin wall, $c = 2/3$ (**ASSUMPTION**). A solid ball would give $K_g$ = 122.3 (+19%) and different effective angles.
- **Friction of the roll servo** ($d_s$ = 2.6°) is a **hypothesis**, built from the roll breakaway band (4.8°), the 2° backlash and a rolling resistance of 0.1° per side.
- **Servo dead band** of 1 µs: a value reported by the team as declared by the manufacturer (TowerPro); the manufacturer's datasheet of the MG945 was not found and retailers list 1–5 µs.
- **Backlash** of 2° was measured with a phone, not per axis; the compensation in the model is perfect ($\hat b = b$); a wrong $\hat b$ was not studied.
- **Plate off level.** The 0.5° is an example value; the real residual trim is not measured.
- **One axis.** Step 4 models only y/roll; pitch is assumed to behave alike. No coupling between axes, no maze walls.
- **Model replay.** The model reproduces the first 0.6 s of the 2 December run but not its oscillation (peak of about 36–39 mm against 51.6 mm; reversals 76 ms earlier).
- **Left out on purpose (D2):** height of the ball above the pivot axis (less than 3% effect on the motion), rolling resistance (0.1°), camera noise (0.1 mm), conditional anti-windup, the dependence of $\alpha$ on the real frame time, and the shift of the maze in the image due to the fixed homography.
- **$\sin\theta \approx \theta$** (error 0.18% at 6°).
- **Numerics.** Simulink agrees with the state-space or discrete model within 0.02 mm (step 2) and 0.29% of the signal (step 3).
- **One kind of test.** All designs were judged on a 20 mm step, from rest, on one axis.

## 12. Revision for the oral presentation

Try to answer each question before opening the answer.

### Step 1 — the ball

**Q1. Why is the ball a double integrator, and what does that mean for the controller?**

<details>
<summary>Answer</summary>

The tilt sets the *acceleration* ($\ddot x = K\theta$), so position is two integrations away from the command: $G(s) = K/s^2$, two poles at $s = 0$. With the plate level the ball keeps its velocity and never returns by itself, so all the stability must come from the controller. Because the plant already has two integrators, a constant reference is tracked without integral action in the controller.

</details>

**Q2. Derive $K$ for a ball rolling on an incline. What changes between a solid and a hollow ball?**

<details>
<summary>Answer</summary>

Newton: $m\ddot x = mg\sin\theta - F$. Euler: $J\dot\omega_b = FR$. Pure rolling: $\ddot x = R\dot\omega_b$. Eliminating $F$: $\ddot x = \dfrac{g}{1+J/(mR^2)}\sin\theta \approx K\theta$ with $J = c\ mR^2$ and $K = g/(1+c)$. Solid sphere: $c = 2/5$, $K = \tfrac57 g$ = 122.3 mm/s² per degree. Thin hollow sphere: $c = 2/3$, $K = \tfrac35 g$ = 102.7 mm/s² per degree (the study's assumption). Less rotational inertia means more acceleration.

</details>

**Q3. The plate is tilted by 2°. How fast does the ball accelerate and how far does it go in 1 s?**

<details>
<summary>Answer</summary>

$a = K_g\cdot 2^\circ = 102.7\cdot 2 \approx 205$ mm/s². From rest, $x = \tfrac12 a t^2$: about 103 mm at $t = 1$ s (Figure 2), and 100 mm are covered in 0.99 s.

</details>

### The controller in the code

**Q4. Why does the derivative act on the measured velocity and not on the error?**

<details>
<summary>Answer</summary>

With a constant reference $\dot e = -v$, so the two are the same. When the waypoint jumps, $\dot e$ contains a spike and the command kicks; $-k_d v$ does not. The model must also reproduce the code that runs on the bench (decision D5). The velocity is the difference of two *filtered* positions, so the filter's lag is part of the loop.

</details>

**Q5. What do the integral clamp and the conditional anti-windup do, and which one matters in step 4?**

<details>
<summary>Answer</summary>

The clamp limits the sum $\sum eT$ to ±25 mm·s, so the integral contributes at most $k_i\cdot 25$ (0.085° for $k_i$ = 0.0034). The conditional rule freezes the integral when the output is saturated and the error would push it further. The clamp matters in step 4, because it stops the integral from breaking through the backlash dead zone. The conditional rule only acts in saturation and is not modelled.

</details>

### Step 2 — PID without delay

**Q6. Why does proportional action alone oscillate forever?**

<details>
<summary>Answer</summary>

With $k_i = k_d = 0$ the polynomial is $s^2 + K_g k_p = 0$: poles $\pm j\sqrt{K_g k_p}$, on the imaginary axis. It is a frictionless mass on a spring. For $k_p$ = 0.08 the frequency is 2.87 rad/s (period about 2.2 s), and the ball swings between 0 and 40 mm around a target of 20 mm.

</details>

**Q7. What error does a PD leave when the plate is off level, and why does the I term remove it?**

<details>
<summary>Answer</summary>

At rest $\ddot x = 0$, so $\theta = -\varepsilon$; the PD can only produce that command through an error $e_\infty = -\varepsilon/k_p$ (6.25 mm for $\varepsilon = 0.5^\circ$, $k_p = 0.08$). The integral keeps growing until the error is exactly zero, so it supplies the command $-\varepsilon$ by itself. A controller needs an integrator to reject a constant disturbance on the plant input; the two integrators of the plant do not help for that.

</details>

**Q8. How do you get $k_p$, $k_i$, $k_d$ from the desired poles, and why does the PID overshoot more than the prototype?**

<details>
<summary>Answer</summary>

Match $(s^2 + 2\zeta\omega_n s + \omega_n^2)(s+p)$ to $s^3 + K_g k_d s^2 + K_g k_p s + K_g k_i$: $k_p = (\omega_n^2 + 2\zeta\omega_n p)/K_g$, $k_i = \omega_n^2 p/K_g$, $k_d = (2\zeta\omega_n + p)/K_g$. With $\zeta = 0.7$, $\omega_n = 3$, $p = 0.52$: 0.109 / 0.046 / 0.046. The overshoot is 36% against 4.6% because the PI adds a zero at $-k_i/k_p = -0.42$ rad/s, which the second-order prototype does not have (with no offset the reference step already gives 21%), and because the 0.5° offset already pushes the ball before the step.

</details>

**Q9. Without delay all gain sets tried are stable. What does this tell you about the 2 December failure?**

<details>
<summary>Answer</summary>

The 2 December gains (0.18 / 0.01 / 0.12) give closed-loop poles at −10.6, −1.68 and −0.058 and a damping of 1.43 in the PD part: stable and overdamped. So the failure cannot come from the gains alone; the missing ingredient is the delay, which step 3 adds.

</details>

### Step 3 — delay and sampling

**Q10. How was the loop delay of 121 ms estimated?**

<details>
<summary>Answer</summary>

The first command of the 2 December run is a step test: the roll jumps from 2° to 6° while the ball is at rest. After a delay the ball follows $y = y_0 + \tfrac a2 (t-L)^2$. Fitting $L$ and $a$ on 15 frames gives 116 ms (rms 0.04 mm) between the command written on the serial port and the frame in which the ball is seen moving, with $a$ = 359 mm/s² (3.5° effective out of 4°). Adding 4.5 ms of PC processing gives $L$ = 121 ms = 2.5 frames. It comes from one run and must be re-measured.

</details>

**Q11. Why was 231 ms not the loop delay?**

<details>
<summary>Answer</summary>

231 ms was the apparent delay at the *reversals* of the command: the time from the sign change of the command to the sign change of the ball's acceleration. At a reversal the plate must cross the backlash and the breakaway friction, so the ball reacts late. The first step from rest does not have this problem. Step 4 revised the explanation: the real reversals average 220 ms, 99 ms above $L$, and the model (backlash and servo speed) explains only about 23 of those 99 ms; about 76 ms remain unexplained.

</details>

**Q12. Why does a delay limit the gain, and what are the numbers?**

<details>
<summary>Answer</summary>

The delay adds a phase lag $\omega L$ that eats the lead provided by the D term, so the D action arrives too late and feeds the oscillation; the larger the gains, the worse it is. The maximum stable $k_p$ (PD, best $k_d$) is 0.172, 0.136, 0.102, 0.054 °/mm for $L$ = 100, 121, 150, 231 ms. The 2 December gains tolerate only 54 ms; the e0r2 gains (0.08 / 0 / 0.07) tolerate 122 ms, exactly on the limit at 121 ms.

</details>

**Q13. Why is the design done for 150 ms, and why is $k_i$ = 0.0034?**

<details>
<summary>Answer</summary>

150 ms gives margin over the 121 ms because there is a single measurement, the frame-period jitter is large (95th percentile of 62.7 ms, mean 48.8 ms) and the servo has a ramp. The PD is found by a grid search (overshoot ≤ 10%, shortest 5% settling): $k_p$ = 0.035, $k_d$ = 0.0275, settling 1.15 s. Then $k_i$ is the largest value (by bisection) that keeps the overshoot ≤ 10%: 0.0034, zero of the PI at about 0.10 rad/s. The result tolerates up to 303 ms.

</details>

### Step 4 — saturation, servo, backlash

**Q14. What is the dead zone created by the backlash, and what is its size?**

<details>
<summary>Answer</summary>

A plate with a play $b$ does not move until the servo has crossed half the gap, $b/2$ = 1° for $b$ = 2°. With a proportional command $k_p e$, this happens only for errors above $(b/2)/k_p$: 29 mm with $k_p$ = 0.035 (and 12.5 mm with 0.08). Below that, the servo moves and the plate does not.

</details>

**Q15. Why can the integral not break the dead zone, and where does the limit cycle come from?**

<details>
<summary>Answer</summary>

`integral_limit` = 25 mm·s caps the integral contribution at $k_i\cdot 25$: 0.085°, 0.218°, 0.348° for the three designs. With a 20 mm error the P term gives 0.70°, so the command reaches 0.785° and 0.918° for the first two (under 1°: the plate never moves) and 1.048° for the third (the plate starts). Once it starts, backlash plus integral sustains a limit cycle (67 mm peak-to-peak, period 3.6 s): the integral charges while the plate is in the gap, the plate jumps, the ball overshoots, and the integral must discharge across the gap on the other side.

</details>

**Q16. How does the software backlash compensation work, and what does it achieve?**

<details>
<summary>Answer</summary>

The command sent to the servo is $\theta + (\hat b/2)\cdot\mathrm{dir}$, with $\mathrm{dir}$ = ±1 the direction in which the command is moving. The servo is therefore always $\hat b/2$ ahead, so the plate rests on the right edge of the gap and follows the command with no dead zone when $\hat b = b$. Result: the ball is within ±2 mm in 1.1 s, with a residual oscillation of 1.1 mm peak-to-peak caused by the servo dead band; with 76 ms of extra delay, 1.6 s. On the bench it needs the backlash measured per axis and a hysteresis on the direction.

</details>

**Q17. Which results are not solid yet, and what could make the remedy fail?**

<details>
<summary>Answer</summary>

Camera latency and servo speed cannot be separated with the 2 December run; at reversals the model reacts 76 ms earlier than the real run; the real first peak is 51.6 mm against about 36–39 mm in the model. The roll servo may have friction of about 2.6° (the roll breakaway band is 4.8° against 2.2° on pitch): in that case a 0.70° command never starts the servo, even with the backlash compensated (error stays at 20 mm). The first bench test is the slow roll ramp that decides this. Also, the three designs rise equally fast (same kp and kd); the ±2 mm entry time is 1.1 s at ≤ 10% and 3.6–3.8 s at 20–30% only because the larger overshoot (3.6 and 5.5 mm) leaves the 2 mm band, and more integral only speeds the recovery of an off-level plate (20, 8, 5 s).

</details>

### Ten things to remember

1. The ball is a double integrator: $\ddot x = K_g\theta$, with $K_g$ = 102.7 mm/s² per degree for a hollow ball (assumption); the plate sets the acceleration.
2. The closed loop is $s^3 + K_g k_d s^2 + K_g k_p s + K_g k_i = 0$: P sets the speed, D the damping, I removes the error $\varepsilon/k_p$ from an off-level plate.
3. Without delay every gain set tried is stable and overdamped: the 2 December gains are too high for the measured delay.
4. Loop delay $L$ = 121 ms = 116 ms (command → ball seen moving) + 4.5 ms (PC); one run only. The 231 ms was the apparent delay at reversals.
5. Delay limits gain: maximum stable $k_p$ is 0.172, 0.136, 0.102, 0.054 °/mm at 100, 121, 150, 231 ms.
6. The 2 December gains tolerate 54 ms (unstable at 121 ms); the e0r2 gains sit on the limit (122 ms).
7. Proposed gains 0.035 / 0.0034 / 0.0275, sized at 150 ms with overshoot ≤ 10%; they tolerate 303 ms.
8. A 2° backlash creates a dead zone $(b/2)/k_p$ = 29 mm; the integral clamp (0.085°) cannot break it; with more integral a 67 mm peak-to-peak limit cycle appears.
9. Compensating $\pm \hat b/2$ in the direction of the command restores the backlash-free behaviour (±2 mm in 1.1 s, 1.1 mm peak-to-peak, still 1.6 s with +76 ms); it needs backlash per axis and hysteresis.
10. Bench first: roll-servo friction (2.6° hypothesis), backlash per axis, total delay, camera latency. Open: 76 ms at reversals, camera against servo, residual trim.

## Appendix A — How to run

**Software.** MATLAB R2026a was used for everything in this report. It needs the Control System Toolbox (`ss`, `tf`, `c2d`, `feedback`, `stepinfo`, `lsim`, `absorbDelay`) and Simulink. The course requires R2025b; the scripts were **not tested** on that release.

**Layout.** One folder per step, each with its script and its Simulink model:

| Step | Script | Model |
|---|---|---|
| 1 | `passo1/passo1_pallina.m` | `modello_passo1.slx` |
| 2 | `passo2/passo2_pid.m` | `modello_passo2.slx` |
| 3 | `passo3/passo3_ritardo.m` | `modello_passo3.slx` |
| 4 | `passo4/passo4_nonlineare.m` | `modello_passo4.slx` |

**Running a step.** Open the script in MATLAB and press F5 (Run). Each script:

1. computes the numbers and prints them in the console (the console lines quoted in this report come from there);
2. **rebuilds its Simulink model from scratch** (it deletes and regenerates the `.slx`, so that the model never drifts from the script), opens it if the desktop is available, and simulates it;
3. checks itself with `assert`: if a result differs from the formula, it stops with an error.

After the run, the variables needed to press Run in Simulink again stay in the workspace (`K` and `theta0` in step 1; the PID gains in steps 2–4; `gioco`, `bComp`, `dsOn` in step 4). Edits made by hand in the Simulink model are lost at the next F5: carry them into the script (function `creaModello`).

**Data.** Steps 3 and 4 read the log of the 2 December run, `closedloop_enrico_20261202_190233.csv`. The script looks for it first in `dati/` (two folders above the step folder) and, if it is not there, in `docs/bench_data/` of the team repository. Step 4 takes about a minute and a half.

**Figures.** `report/export_figures.m` regenerates all 11 images of this report in `report/figures/` (150 dpi, English labels, about 2 minutes). From Git Bash, in the folder that contains `passo1` … `passo4` and `report`:

```
matlab -batch "run('report/export_figures.m')"
```

Setting `onlySteps = [3 4];` in the workspace re-exports only those steps. The step scripts overwrite their own `.slx` files and temporary folders at every run, as designed. The block names in the Simulink diagrams of this report were translated into English in memory only; the `.slx` files on disk keep the Italian names (Appendix B).

## Appendix B — Italian → English glossary

The scripts were written with Italian names, comments and printouts. This table lets a non-Italian reader follow them.

**Words used in comments and printouts**

| Italian | English |
|---|---|
| pallina | ball |
| piano | plate (the tilting plane) |
| gioco | backlash, play of the plate linkage |
| ritardo | delay |
| ritardo dell'anello | loop delay |
| taglio | clip, saturation of the command |
| corsa vera, corsa del 02/12 | real run (the logged closed-loop run of 2 Dec); "corsa" can also mean travel or stroke |
| vera, vero | real |
| assestamento (assest.) | settling (time) |
| sovraelongazione | overshoot |
| (piano) fuori bolla / in bolla | (plate) off level / level (as read on a spirit level) |
| banda morta | dead band |
| zona morta | dead zone |
| attrito | friction |
| attrito di primo distacco, distacco | breakaway friction (static friction at the start of motion), breakaway |
| rotolamento | rolling |
| inversioni | reversals (of the command) |
| picco, picco-picco | peak, peak-to-peak |
| scarto | deviation, residual |
| errore finale, errore medio | final error, mean error |
| inclinazione, inclinazione max | tilt, maximum tilt |
| comando | command |
| guadagno, guadagni | gain, gains |
| anello, anello chiuso | loop, closed loop |
| impianto | plant |
| passo | step (a stage of the study, or an integration step) |
| gradino | step (input signal) |
| campione | sample |
| velocità | velocity, speed |
| integrale, somma | integral, sum |
| elaborazione | processing |
| taratura, tarato | calibration, calibrated |
| IPOTESI | ASSUMPTION |
| misurato, dichiarato | measured, declared |
| prova, provati | trial, tried |
| scelto | chosen |
| meno peggio | least bad |
| regge fino a | tolerates up to |
| senza, con | without, with |
| oggi, come oggi | today, as today |
| compensato (nel software) | compensated (in the software) |
| ultimi 10 s | last 10 s |
| periodo | period |
| mai | never |
| polinomio, poli, stati | polynomial, poles, states |
| verifica | check, verification |
| rigenera | regenerates |

**Frequent variable and function names**

| Name | Meaning |
|---|---|
| `Kg`, `Kgrado` | $K_g$, acceleration per degree of tilt |
| `cJ` | $c$, shape factor of the ball |
| `eps0`, `epsEs` | $\varepsilon$ and its example value (0.5°) |
| `qui` | "here": the folder of the script |
| `fileLog` | path of the 2 Dec log |
| `provati` | list of the gain sets tried |
| `scelto` | chosen design |
| `pidDaPoli` | PID from the poles (pole placement) |
| `polChar`, `poli`, `anello` | characteristic polynomial, poles, closed-loop state-space model |
| `xRef`, `tGrad` | amplitude and time of the reference step |
| `tProc`, `tPc` | processing time on the PC |
| `Lstep`, `aStep` | delay and acceleration of the first step (step 3) |
| `Lprog` | design delay (150 ms) |
| `Smax` | maximum overshoot allowed |
| `conRit` | "with delay": builds the discretised plant with delay |
| `casiL` | delay cases (100, 121, 150, 231 ms) |
| `mappa`, `kpMax` | stability map, maximum stable $k_p$ |
| `polCL` | closed-loop polynomial |
| `ritardoMax` | maximum tolerated delay |
| `transitorio` | transient: overshoot and settling time |
| `creaModello` | creates the Simulink model |
| `satLo`, `satHi` | lower and upper limits of the command |
| `intLim` | integral limit (`integral_limit`) |
| `Lact`, `Lcam` | delay after the PID, delay in the camera |
| `wE0r2` | servo speed taken from e0r2 |
| `tauS` | time constant of the servo |
| `gioco`, `bComp` | $b$ and $\hat b$ |
| `dsRoll`, `dsOff`, `dsOn` | servo friction of the roll, servo dead band, servo start threshold |
| `vera` | data of the real run (`tC` frame times, `tI` command times, `x`, `cmd`, `inv` reversals) |
| `inversioni`, `gradino` | functions that measure the reversals and fit the first step |
| `veri` | gains of the real run |
| `wV`, `LcamV`, `replay` | servo speeds tried, the camera delays found, the replays |
| `dExtra` | the extra delay of 76 ms |
| `prog`, `conf` | the three designs, the five configurations |
| `metriche` | metrics: `sovr` overshoot, `t2` time to ±2 mm, `pp` peak-to-peak, `per` period, `em` mean error |
| `leggi`, `simula`, `impostaVar` | read the output, simulate, set variables |

**Simulink block names on disk** (the diagrams in this report show them in English)

| Italian | English |
|---|---|
| `camera` | camera (ZOH sampler) |
| `filtro EMA` | EMA filter |
| `velocita` | velocity |
| `errore` | error |
| `somma e*T` | sum of $e\ T$ |
| `r campionato` | sampled $r$ |
| `piano fuori bolla` | plate off level |
| `theta reale` | actual $\theta$ |
| `ritardo L`, `ritardo camera Lcam`, `ritardo PC+seriale+PWM Lact` | delays $L$, $L_{cam}$, $L_{act}$ (PC + serial + PWM) |
| `taglio` | saturation |
| `variazione comando`, `verso` | command change, direction |
| `compensazione gioco` | backlash compensation |
| `comando al servo` | servo command |
| `errore servo`, `guadagno servo` | servo error, servo gain |
| `attrito servo` | servo stiction (relay) |
| `velocita max w` | maximum speed $w$ |
| `servo attivo` | servo active |
| `gioco` | backlash |
| `comando e piano` | command and plate |
| `x e r` | $x$ and $r$ |

## Appendix C — Full parameter table

"Measured" is measured by the team (on the 2 December run, with a phone, or on the bench). "Declared" is stated by a manufacturer, or reported by the team as such, without our own measurement. "Assumed" is an assumption of this study. "Calibrated" is tuned in this study on the 2 December run. "Computed" follows from other entries.

| Parameter | Value | Unit | Source |
|---|---|---|---|
| gravity $g$ | 9810 | mm/s² | constant |
| ball | 14 mm, hollow, plastic | — | declared (2 Dec run) |
| shape factor $c$ | 2/3 | — | assumed (thin wall; solid would be 2/5) |
| $K$ | 5886 | mm/s² per rad | computed ($\tfrac35 g$) |
| $K_g$ | 102.7 (solid: 122.3) | mm/s² per degree | computed |
| tilt limit (firmware, `tilt_max_deg`) | ±6 | degrees | config |
| roll trim (`roll_trim_deg`) | +2.0 | degrees | config |
| `integral_limit` | 25 | mm·s | config |
| gains of the 2 Dec run $k_p$ / $k_i$ / $k_d$ | 0.18 / 0.01 / 0.12 | °/mm, °/(mm·s), °/(mm/s) | config |
| gains of e0r2 | 0.08 / 0 / 0.07 (and 0.08 / 0 / 0.10 with the camera at 50 ms) | same | team simulation |
| frame period $T$ | 48 (mean of the run: 48.8) | ms | measured |
| frame jitter, 95th percentile | 62.7 | ms | measured (2 Dec run, 1451 frames) |
| filter cutoff parameter $f_c$ (the discrete filter has its $-3$ dB point at 3.0 Hz and an e-folding time of 56 ms) | 4.5 | Hz | config (`lpf_cutoff_hz`); the 3.0 Hz and 56 ms are computed |
| $\alpha$, $\beta$ | 0.576, 0.424 | — | computed |
| command → ball seen moving | 116 | ms | measured (1 run, fit over 15 frames) |
| first-step acceleration | 359 (3.5° effective of 4°) | mm/s² | measured (1 run) |
| PC processing, frame → command | 4.5 | ms | measured |
| serial acknowledgement (round trip) | 4.6 | ms | measured (dedicated serial test) |
| loop delay $L$ | 121 (= 2.5 frames) | ms | measured (1 run) |
| design delay $L_{prog}$ | 150 | ms | chosen |
| PWM period | 20 | ms | declared (servo PWM at 50 Hz) |
| $L_{act}$ | 16.8 (4.5 + 2.3 + 10) | ms | measured + half of the PWM period |
| $L_{cam}$ | 61 (alternatives: 44, 26, 2) | ms | calibrated on the 2 Dec run |
| servo speed $w$ | 56 (alternatives: 40, 30, 22) | °/s of plate | assumed (e0r2: 282 °/s × 0.2) |
| servo time constant $\tau_s$ | 10 | ms | assumed |
| servo dead band | 0.018 (1 µs × 1.80° per 100 µs) | degrees of plate | declared |
| plate backlash $b$ | 2 (peak-to-peak) | degrees | measured with a phone |
| compensated backlash $\hat b$ | 0 or 2 | degrees | proposal |
| roll breakaway band | 4.8 | degrees | measured (team stiction data) |
| pitch breakaway band | 2.2 | degrees | measured (team stiction data) |
| ball rolling resistance | 0.1 | degrees | assumed (not modelled) |
| servo friction of the roll $d_s$ | 2.6 (= 4.8 − 2 − 2 × 0.1) | degrees of plate | **assumed** (hypothesis) |
| breakaway of the servo under a slow ramp | 150–170 | µs of pulse width | measured (a team test) |
| camera noise | 0.1 | mm | assumed (not modelled) |
| example plate off level $\varepsilon$ | 0.5 | degrees | example value, not measured |
| reference step | 20 | mm | chosen |
| example pole placement $\zeta$, $\omega_n$, $p$ | 0.7, 3, 0.52 | —, rad/s, rad/s | chosen (D6) |
| proposed gains | 0.035 / 0.0034 / 0.0275 | °/mm, °/(mm·s), °/(mm/s) | computed (design, D10) |
| variants $S \le 20$% and $S \le 30$% | $k_i$ = 0.0087 and 0.0139 (same $k_p$, $k_d$) | °/(mm·s) | computed |
| maze shift in the image at 6° (fixed homography) | about 4 (roll), 8 (pitch) | mm | estimated, not verified |
| solver, step 2 and step 4 | ode4, 1 ms | — | script |
| solver, step 3 | ode4, 0.1 ms | — | script |
