# Verified Academic References & State-of-the-Art (SotA) Justification

This document provides **verified, primary bibliographic references** for every mathematical formula, algorithmic choice, and engineering trade-off in the Autonomous Modular Robotic Labyrinth Solver, aligned with Prof. Dr. Ramón A. Suárez Fernández's *Visión por Computador* course (ETSII – UPM).

---

## 1. Formula-by-Formula & Algorithm Provenance

| Pipeline Stage | Method / Mathematical Model | Verified Primary Reference | Course Alignment |
| :--- | :--- | :--- | :--- |
| **1. Optical Model & Lens Distortion** | Pinhole model, thin lens equation $\frac{1}{d_o}+\frac{1}{d_i}=\frac{1}{f}$, barrel/pincushion distortion | **[1] Szeliski (2022)**, Ch. 2.2 (Image Formation, Optics) | Directly taught in *Ingeniería de Visión* |
| **2. Planar Perspective Rectification** | 2D projective homography $\tilde{\mathbf{x}}' \sim \mathbf{H}\tilde{\mathbf{x}}$ in $\mathbb{P}^2$, estimated from 4 coplanar colored corner markers via DLT (`cv2.getPerspectiveTransform`) | **[1] Szeliski (2022)**, Ch. 2.1 (Fig. 2.4) & Ch. 8.1–8.2; **[2] Hartley & Zisserman (2004)**, Ch. 4 (Direct Linear Transformation) | Homogeneous 2D projective transform ($3\times 3$, 8 DOF) taught in *Transformaciones 2D*; 4-point DLT estimation and radial undistortion hooks grounded in Szeliski / Hartley & Zisserman |
| **3. Maze Wall Segmentation** | Gaussian pre-filtering + Otsu (`graythresh`), adaptive Gaussian threshold (`adaptthresh` for uneven lighting), or HSV chromatic gating (`wall_mode="hsv"` for cyan highlighter walls) + binary morphological Opening $\to$ Closing | **[3] Otsu (1979)**; **[1] Szeliski (2022)**, Ch. 3.3 (Neighborhood operators & Binary Morphology) | Gaussian filtering (no box artifacts), Otsu (`graythresh`), adaptive thresholding (`adaptthresh`), morphological opening/closing/fill, HSV space, and connected-component labeling (`bwlabel`) directly taught in class |
| **4. Chromatic Ball & Marker Segmentation** | RGB $\to$ HSV conversion decoupling chromaticity ($H, S$) from luminance ($V$), followed by morphological opening/closing + contour area/circularity gating | **[1] Szeliski (2022)**, Ch. 2.3.2 (Color spaces) & Ch. 3.3 (Morphology); **[4] Gonzalez & Woods (2018)**, Ch. 6 | HSV color segmentation (class-recommended for lighting robustness) and morphological noise removal directly taught in class |
| **5. Sub-pixel Centroid Extraction** | Spatial image moments $x_c = M_{10}/M_{00}$, $y_c = M_{01}/M_{00}$ (`cv2.moments`) + area/circularity gating *(HoughCircles not used)* | **[4] Gonzalez & Woods (2018)**, Ch. 11 (Region descriptors); **[5] Hu (1962)** (original moment formulation) | Classical binary region centroid descriptor (external extension beyond class Sobel/Canny/Watershed/Snakes contour tools) |
| **6. Centroid & Velocity Low-Pass Filtering** | 1st-order recursive digital low-pass filter (EMA): $p_f(k) = \alpha p(k) + (1-\alpha)p_f(k-1)$ with $\alpha = \frac{2\pi f_c \Delta t}{1 + 2\pi f_c \Delta t}$ (backward-Euler discretization of $G(s)=\frac{1}{1+\tau s}$). Prevents $1/\Delta t$ noise amplification in velocity derivative | **[6] Åström & Hägglund (2006)**, Ch. 3 (Derivative filtering in PID); **[7] Oppenheim & Schafer (2010)**, Ch. 7 (Discrete-time IIR filters) | Corrects D2 citation error (previously mis-attributed to Hu 1962) and grounds $\alpha$ in cutoff frequency $f_c$ (course *Tracking y Movimiento* covers small-motion assumption, drift, optical flow, and SIFT) |
| **7. Obstacle Inflation & Clearance Map** | Morphological dilation at full rectified resolution (`500×500 px`, `0.4 mm/px`) by $R_{\text{ball}} + m_{\text{safe}}$, plus exact linear-time **Euclidean Distance Transform (EDT)** $D(n)$ (`cv2.distanceTransform`) | **[1] Szeliski (2022)**, Ch. 3.3 (Distance transforms); **[8] Felzenszwalb & Huttenlocher (2012)**; **[9] Borgefors (1986)** | EDT is part of Szeliski Ch. 3.3; linear-time exact Euclidean metric |
| **8. Center-Corridor A\* Path Planning** | Cost-weighted A\* on a `100×100` grid (`2 mm/cell`): edge cost accumulates non-negative wall-clearance penalty in $g(n)$: $g(n) = g(p) + d(p,n) + w_{\text{dist}}\frac{1}{1 + D(n)}$, with admissible Euclidean heuristic $h(n) = \|n - n_{\text{goal}}\|_2$ and $f(n) = g(n) + h(n)$ | **[10] Hart, Nilsson & Raphael (1968)** (A\* admissibility & optimality) | Fixes D2 Eq. (5) so $h(n)$ remains strictly admissible ($h(n) \le h^*(n)$ because penalty $\ge 0$) |
| **9. Rolling-Sphere Plant Dynamics** | Pure rolling without slip of a solid sphere ($J = \frac{2}{5}mR^2$): $\ddot{x} = \frac{5}{7}g\sin\theta_x - b\dot{x}$ *(Note: for a hollow sphere $J = \frac{2}{3}mR^2 \Rightarrow \frac{3}{5}g\sin\theta_x$)* | **[11] Awtar et al. (2002)**, *Mechatronics*, 12(2), pp. 217–228 | Standard ball-and-plate Lagrangian/Newton-Euler derivation |
| **10. Dual-Axis Digital PID Regulation** | Decoupled X/Y PID with **derivative on measurement** ($-K_d v_x(k)$ to eliminate derivative kick on waypoint switches), tilt saturation ($[-6^\circ, +6^\circ]$), and conditional-integration anti-windup | **[6] Åström & Hägglund (2006)**, Ch. 3 & Ch. 6 | Standard industrial digital PID practice |
| **11. Closed-Form 2-DOF Linkage IK** | Exact 3D pushrod loop-closure solved onboard ESP32 (`R = Ry(pitch) Rx(roll)`, $\theta_i = \text{atan2}(b,a) - \arccos(c/\sqrt{a^2+b^2})$) | Derived directly from physical CAD geometry (`Design_e1r0`, `Labirinto_ESP32.ino`) and self-verified at boot within `0.01°` | Eliminates host/firmware geometry duplication |

---

The optional steady-state position/velocity filter in pipeline stage 6 uses the
discrete algebraic Riccati equation with $F=\begin{bmatrix}1&\Delta t\\0&1\end{bmatrix}$,
$H=[1,0]$, $Q=\sigma_a^2gg^\top$ for $g=[\Delta t^2/2,\Delta t]^\top$ (piecewise-constant
random acceleration), and $R=\sigma_r^2$. The stabilizing solution gives
$r=(4+\lambda-\sqrt{8\lambda+\lambda^2})/4$ for
$\lambda=\sigma_a\Delta t^2/\sigma_r$, and the gain is
$K=[1-r^2,\ 2(1-r)^2/\Delta t]^\top$. With variable frame timing the code evaluates
the fixed-period solution at the current interval. The tests compare the closed form
with covariance iteration at two fixed frame periods.

Relative mode fits raw positions locally to $p(t) = p_c + v_c(t-t_c) + a_c(t-t_c)^2/2$
by least squares. For each tilt axis, it subtracts the inferred rolling tilt
$s(a_c/K + f\,\mathrm{sign}(v_c))$ from the delayed play-model plate angle.
The signs come from the configured coordinate transform. The plant gain follows
stage 9, with bench-derived delay, play widths and friction recorded in the
project context and test log. A scalar recursive update clips large innovations
and discounts overlapping windows. Its SD describes uncertainty under the
estimator model. Direction fields run the Dijkstra search below from the
destination on the same inflated grid, using symmetric edge costs that decrease
with clearance over the first 4 mm outside inflation.

## 2. Algorithmic Complexity Corrections (Replacing D2 Table 7)

For Delivery 3, the complexity table must state exact textbook asymptotic bounds on a 2D 8-connected grid graph with $V = N^2$ vertices and $E \le 8V$ edges:

| Algorithm | Exact Worst-Case Time Complexity | Optimal Path? | Corridor Centering | Notes for `100×100` Grid ($V = 10{,}000$) |
| :--- | :--- | :--- | :--- | :--- |
| **BFS** | $O(V + E)$ | Only for unweighted graphs (ignores $\sqrt{2}$ diagonals and clearance costs) | No | Cannot integrate continuous EDT clearance weights |
| **Dijkstra (binary heap)** | $O((V + E)\log V)$ | Yes | Yes (if EDT in edge cost) | Explores isotropically in all directions without goal guidance |
| **A\* with EDT cost in $g(n)$ (Selected)** | $O((V + E)\log V)$ worst-case; significantly fewer expanded states in practice via admissible $h(n)$ | **Yes** (admissible $h(n)$) | **Yes** (tunable via $w_{\text{dist}}$) | Executed **once** at maze initialization (profiled experimentally in ms) |
| **Morphological Skeletonization** | $O(P \cdot k)$ ($P$ = pixels, $k$ = iterations) | Shortest along skeleton only | Inherent (medial axis) | Sensitive to wall-boundary noise creating spurious skeleton spurs |

---

## 3. State-of-the-Art (SotA) Comparison (Required for Delivery 3)

| System / Reference | Platform & Actuation | Vision Pipeline | Planning & Control | Key Trade-off vs. Our System |
| :--- | :--- | :--- | :--- | :--- |
| **Awtar et al. (2002)** [11] *(RPI)* | 2-DOF ball-on-plate, DC servos | Overhead camera / resistive sensor | Classical nonlinear model + PID / state-space | Canonical mechatronic benchmark; open plate without modular maze planning |
| **CyberRunner — Bi & D'Andrea (2024)** [12] *(ETH Zurich, ICRA 2024)* | Automated Brio wooden labyrinth, 2 motorized knobs | Overhead camera tracking marble state | Data-augmented Model-Based Reinforcement Learning (MBRL) | Surpasses expert humans after ~6 h physical training on one fixed maze; **requires retraining** if maze changes. Our classical CV + A\* + PID solves **arbitrary reconfigurable mazes zero-shot** without training data |
| **ahmed-salama7 / ball-balancing-robot** [13] *(Open-Source GitHub)* | 3-RRS parallel plate, 3 servos + STM32/Arduino | Python OpenCV HSV tracking via USB webcam | Discrete PID + 3-RRS IK over serial | Proves real-time viability of Python/OpenCV + UART microcontroller split; no path planning |
| **jihadsamarji / Ball-Plate-Control** [14] *(MSc Thesis / GitHub)* | 2-axis tilting plate, 2 servos + Arduino | Overhead webcam + OpenCV color tracking | Digital PI-D control loops | Validates decoupled dual-axis PID on 2-DOF servo plate; no maze extraction |
| **Our System (UPM, 2026)** | Modular 220×220 mm 2-DOF fibreboard + PLA pin-joint gimbal, 2× MG945 + ESP32 | 4 colored corner markers (DLT homography) + Otsu walls + HSV/moments ball + 1st-order LPF | Full-res dilation + EDT + Cost-Weighted A\* (`100×100`) + Decoupled PID + Onboard closed-form IK | 100% explainable, zero-shot reconfigurable modular maze (< 3 min), deterministic low-cost hardware, experimental end-to-end latency profiling |

---

## 4. Full Bibliography

1. **R. Szeliski**, *Computer Vision: Algorithms and Applications*, 2nd ed. Springer, 2022. Available: `http://szeliski.org/Book/`
2. **R. Hartley and A. Zisserman**, *Multiple View Geometry in Computer Vision*, 2nd ed. Cambridge University Press, 2004.
3. **N. Otsu**, "A Threshold Selection Method from Gray-Level Histograms," *IEEE Transactions on Systems, Man, and Cybernetics*, vol. 9, no. 1, pp. 62–66, Jan. 1979.
4. **R. C. Gonzalez and R. E. Woods**, *Digital Image Processing*, 4th ed. Pearson, 2018.
5. **M.-K. Hu**, "Visual Pattern Recognition by Moment Invariants," *IRE Transactions on Information Theory*, vol. 8, no. 2, pp. 179–187, Feb. 1962.
6. **K. J. Åström and T. Hägglund**, *Advanced PID Control*. ISA – The Instrumentation, Systems, and Automation Society, 2006.
7. **A. V. Oppenheim and R. W. Schafer**, *Discrete-Time Signal Processing*, 3rd ed. Pearson, 2010.
8. **P. F. Felzenszwalb and D. P. Huttenlocher**, "Distance Transforms of Sampled Functions," *Theory of Computing*, vol. 8, no. 19, pp. 415–428, Sept. 2012.
9. **G. Borgefors**, "Distance Transformations in Digital Images," *Computer Vision, Graphics, and Image Processing*, vol. 34, no. 3, pp. 344–371, 1986.
10. **P. E. Hart, N. J. Nilsson, and B. Raphael**, "A Formal Basis for the Heuristic Determination of Minimum Cost Paths," *IEEE Transactions on Systems Science and Cybernetics*, vol. 4, no. 2, pp. 100–107, July 1968.
11. **S. Awtar, C. Bernard, N. Boklund, A. Master, D. Ueda, and K. C. Craig**, "Mechatronic design of a ball-on-plate balancing system," *Mechatronics*, vol. 12, no. 2, pp. 217–228, Mar. 2002. DOI: `10.1016/S0957-4158(01)00062-9`
12. **T. Bi and R. D'Andrea**, "Sample-Efficient Learning to Solve a Real-World Labyrinth Game Using Data-Augmented Model-Based Reinforcement Learning," *Proc. IEEE Int. Conf. on Robotics and Automation (ICRA)*, 2024. arXiv:2312.09906.
13. **A. Salama**, `ball-balancing-robot` (Open-Source Python/OpenCV + STM32 PID/IK implementation), GitHub: `https://github.com/ahmed-salama7/ball-balancing-robot`
14. **J. Samarji**, `Ball-Plate-Control` (MSc Thesis, 2-DOF OpenCV + Arduino PI-D implementation), GitHub: `https://github.com/jihadsamarji/Ball-Plate-Control`
