# Lorenz Attractor — 3D Phase Space Visualizer

[![Live demo](https://img.shields.io/badge/demo-live-brightgreen)](https://lpizziniacofortinet.github.io/lorentz-attractor/) [![License: MIT](https://img.shields.io/badge/license-MIT-blue)](LICENSE)

**▶ [Try it live in your browser](https://lpizziniacofortinet.github.io/lorentz-attractor/)**

An interactive, hardware-accelerated **WebGL2** phase-space simulation of the Lorenz chaotic system:

```math
\dot{x} = \sigma(y - x), \qquad \dot{y} = x(\rho - z) - y, \qquad \dot{z} = xy - \beta z
```

with Lorenz's classic parameters $`\sigma = 10`$, $`\rho = 28`$, $`\beta = 8/3`$ as the default. All three can be changed live.

[![Classic Chaos 3D Phase Space — Lorenz Attractor with orthogonal XY, XZ, YZ projections and equilibrium fixed points](docs/screenshots/classic-chaos.png)](https://lpizziniacofortinet.github.io/lorentz-attractor/)

> The repository and script are named *lorentz*, but the system is named after meteorologist Edward **Lorenz** (1963), not the physicist Hendrik Lorentz.

## Quick Start

The easiest way is the [live demo](https://lpizziniacofortinet.github.io/lorentz-attractor/). To run it yourself: no build step and no dependencies. Open `index.html` in any browser with WebGL2 support (current Chrome, Edge, Firefox or Safari), or serve the folder locally:

```bash
python3 -m http.server 8000
# then open http://localhost:8000
```

## Highlights

- **Multi-Method ODE Integrator** with live switching between **Forward Euler**, **Heun (Improved Euler / RK2)**, **Classic RK4**, and **4th-Order Adams–Bashforth (AB4)**, plus tunable step size $`\Delta t`$ and a live **Compare vs Reference RK4** mode
- **Luminous Additive Ribbons** rendered in WebGL2 with camera-facing antialiased glow filaments that naturally brighten in high-density regions of the strange attractor
- **Live Orthogonal 2D Phase Projections** cast simultaneously onto the $`XY`$, $`XZ`$, and $`YZ`$ walls of the 3D phase-space chamber
- **Butterfly Effect Mode (`Split Δ`)**: spawns twin trajectories separated by $`\Delta x = 10^{-5}`$ with a live $`\log_{10}\|\Delta \mathbf{r}\|`$ Lyapunov divergence readout and overlaid $`x_0(t)`$ vs $`x_1(t)`$ sparkline
- **Equilibrium Fixed Points** ($`O, C^+, C^-`$) and an optional **3D Velocity Vector Field** ($`\dot{\mathbf{r}}`$)
- **Zero dependencies & works offline** — pure HTML, CSS, and WebGL2/JS

## Dynamical Regimes (Presets)

The **Dynamical Regime** panel has six one-click presets. Each sets the parameters, the number of trajectories and the color palette:

| Preset | Parameters | What you see |
|---|---|---|
| **Classic Chaos** (default) | $`\rho = 28`$ | 3 trajectories tracing the familiar two-winged strange attractor |
| **Butterfly Effect** | $`\rho = 28`$, $`\Delta x = 10^{-5}`$ | 2 twin trajectories that start almost together and then visibly separate |
| **Manifold Cloud** | $`\rho = 28`$ | An ensemble of 10 orbits filling out the attractor |
| **Periodic Knot** | $`\rho = 99.96`$ | A single stable periodic orbit inside a periodic window |
| **Pre-Chaos** | $`\rho = 21`$ | Transient chaos: orbits wander before settling onto one of the fixed points $`C^\pm`$ |
| **Stable Spiral** | $`\rho = 14`$ | Orbits spiralling into the stable equilibria $`C^\pm`$ |

All presets use $`\sigma = 10`$ and $`\beta = 8/3`$. Moving any parameter slider leaves the preset; **Defaults** restores the classic values.

| Manifold Cloud (10 orbits) + 3D Velocity Vector Field | Periodic Knot ($`\rho = 99.96`$, Z-Height palette) |
|---|---|
| ![Manifold Cloud with 10 orbits and 3D velocity vector field](docs/screenshots/manifold-vector-field.png) | ![Periodic Knot limit cycle at rho = 99.96](docs/screenshots/periodic-knot.png) |

## Numerical Integration Methods

Because the Lorenz system has no closed-form analytical solution, trajectories must be approximated step-by-step numerically. You can switch between **four classic university ODE integration methods** live in the control panel (implemented in `stepTrajectory` in `lorentz.js`), adjust the step size $`\Delta t`$, or enable **Compare vs Reference RK4** to watch discretization error grow in real time against a 4×-substepped reference RK4 trajectory starting from the exact same point.

Let $`\mathbf{r}_n = (x_n, y_n, z_n)`$ and $`f(\mathbf{r}) = (\dot{x}, \dot{y}, \dot{z})`$:

#### 1. Forward Euler (`euler`) — 1st order, $`O(\Delta t)`$, 1 evaluation/step

```math
\mathbf{r}_{n+1} = \mathbf{r}_n + \Delta t\, f(\mathbf{r}_n)
```

#### 2. Heun's Method / Improved Euler / RK2 (`heun`) — 2nd order, $`O(\Delta t^2)`$, 2 evaluations/step

```math
\begin{aligned}
k_1 &= f(\mathbf{r}_n) \\
k_2 &= f(\mathbf{r}_n + \Delta t\, k_1) \\
\mathbf{r}_{n+1} &= \mathbf{r}_n + \frac{\Delta t}{2}(k_1 + k_2)
\end{aligned}
```

#### 3. Classic Runge–Kutta (`rk4`, default) — 4th order, $`O(\Delta t^4)`$, 4 evaluations/step

```math
\begin{aligned}
k_1 &= f(\mathbf{r}_n) \\
k_2 &= f\!\left(\mathbf{r}_n + \frac{\Delta t}{2}\, k_1\right) \\
k_3 &= f\!\left(\mathbf{r}_n + \frac{\Delta t}{2}\, k_2\right) \\
k_4 &= f(\mathbf{r}_n + \Delta t\, k_3) \\
\mathbf{r}_{n+1} &= \mathbf{r}_n + \frac{\Delta t}{6}(k_1 + 2k_2 + 2k_3 + k_4)
\end{aligned}
```

#### 4. Adams–Bashforth 4 (`ab4`) — 4th-order linear multistep, $`O(\Delta t^4)`$, 1 evaluation/step

Bootstrapped with RK4 for the first 3 steps:

```math
\mathbf{r}_{n+1} = \mathbf{r}_n + \frac{\Delta t}{24}\bigl(55 f_n - 59 f_{n-1} + 37 f_{n-2} - 9 f_{n-3}\bigr)
```

### Method Comparison

| Method | Family | Evals / step | Global Error | Behavior as $`\Delta t`$ increases |
|---|---|---|---|---|
| **Euler** | Single-step | 1 | $`O(\Delta t)`$ | Overshoots tight curves; visibly distorts wings and diverges earliest |
| **Heun (RK2)** | Predictor–corrector | 2 | $`O(\Delta t^2)`$ | Much more accurate than Euler, with a larger stability region |
| **RK4** | Runge–Kutta | 4 | $`O(\Delta t^4)`$ | Gold standard — stays smooth and faithful across chaotic wings and high-$`\rho`$ periodic knots |
| **AB4** | Linear multistep | 1 | $`O(\Delta t^4)`$ | Same 4th-order accuracy as RK4 with only 1 derivative eval/step, but a smaller stability region (blows up at smaller $`\Delta t`$ than RK4) |

![Forward Euler vs Reference RK4 at dt = 0.012 showing discretization overshoot and live log error](docs/screenshots/euler-vs-rk4.png)
*Compare vs Reference RK4 mode with Forward Euler at $`\Delta t = 0.012`$: the cyan Euler trajectory visibly overshoots the coral 4×-substepped RK4 reference orbit while the telemetry HUD tracks $`\log_{10}\|\text{err}\|`$ and the diverging $`x(t)`$ waveforms.*

### What Is Numerical Stability?

In numerical ODE solving, **accuracy** and **stability** are two distinct properties:

- **Accuracy (order)** measures how closely a single step matches the true curve when $`\Delta t`$ is very small (e.g., $`O(\Delta t)`$ vs. $`O(\Delta t^4)`$).
- **Numerical stability** asks a harder question: *if a small rounding or discretization error enters the calculation, does the algorithm damp it out or amplify it at every step until the solution explodes to $`\infty`$?*

#### The Stability Region (Dahlquist Test Equation)

To analyze stability, numerical analysts apply each method to the linear test ODE $`\dot{u} = \lambda u`$ (where $`\mathrm{Re}(\lambda) \lt 0`$, so the true solution decays to $`0`$). A single-step method transforms each step as $`u_{n+1} = R(z)\, u_n`$ with $`z = \lambda \Delta t`$:

- **Forward Euler**: $`R(z) = 1 + z`$ — stable only when $`|1 + z| \le 1`$ (a small circle of radius $`1`$ centered at $`-1`$, so on the negative real axis $`-2 \le \lambda \Delta t \le 0`$).
- **Heun (RK2)**: $`R(z) = 1 + z + \frac{z^2}{2}`$ — the same real-axis interval as Euler ($`-2 \le \lambda \Delta t \le 0`$), but a larger region overall that hugs the imaginary axis much more closely, so it handles oscillatory (complex) eigenvalues far better.
- **RK4**: $`R(z) = 1 + z + \frac{z^2}{2} + \frac{z^3}{6} + \frac{z^4}{24}`$ — much larger stability region, covering down to $`\lambda \Delta t \approx -2.785`$ on the real axis and $`\pm 2.83i`$ on the imaginary axis.
- **AB4**: Because it extrapolates from four past slopes, its stability region shrinks dramatically (only $`-0.3 \le \lambda \Delta t \le 0`$ on the real axis).

#### Why This Matters on the Lorenz Attractor

At every point $`(x, y, z)`$, the Lorenz system has local Jacobian eigenvalues $`\lambda`$ that describe how fast nearby states contract or swirl—and their magnitude grows with $`\sigma`$, $`\rho`$, and the instantaneous distance from the origin. When $`\Delta t`$ is increased until $`z = \lambda \Delta t`$ steps **outside** a method's stability region, errors multiply geometrically every step and the trajectory violently escapes to infinity (**numerical blowup**).

- That is why **AB4** and **RK4** are both 4th-order accurate at small $`\Delta t`$, yet **AB4 blows up at a much smaller $`\Delta t`$ than RK4**.
- **Stability vs. Chaos**: Don't confuse *numerical instability* with the Lorenz system's real physical *chaos*. Even an exact solver exhibits exponential separation between two nearby points on the attractor (largest Lyapunov exponent $`\Lambda_1 \approx 0.906`$; not to be confused with the Jacobian eigenvalues $`\lambda`$ above), yet every true trajectory remains **bounded forever** inside the attractor wings. Numerical instability, by contrast, is a purely algorithmic artifact where the solution leaves the attractor completely and explodes to $`\infty`$.

![Numerical instability blowup: Adams-Bashforth 4 oscillating and escaping to infinity at dt = 0.025 while Reference RK4 stays bounded](docs/screenshots/unstable-blowup.png)
*Numerical instability in action (**AB4** at $`\Delta t = 0.025`$ vs. Reference RK4): both start identically on the attractor, but as $`\lambda \Delta t`$ exceeds AB4's narrow multistep stability boundary, high-frequency parasitic sawtooth oscillations (visible in both the 3D cyan ribbon and the bottom-left $`x(t)`$ sparkline) amplify exponentially until the trajectory shoots out of the phase-space chamber to $`\infty`$, while the coral RK4 reference remains smoothly bounded.*

## Controls

| Action | Control |
|---|---|
| Orbit 3D camera | Drag |
| Pan | Shift + Drag (or Right-Drag) |
| Zoom | Scroll / Pinch |
| Play / Pause | `Space` |
| Reset trajectories | `R` |
| Toggle minimal Zen UI | `H` |
| Camera planes (`3D`, `X–Z`, `X–Y`, `Y–Z`) | `1` – `4` |

### Control Panel

| Section | Settings |
|---|---|
| **System Parameters** | $`\sigma`$ (Prandtl number, 1–30), $`\rho`$ (Rayleigh number, 0.5–110), $`\beta`$ (geometric factor, 0.2–8) |
| **Numerical Integrator** | Euler / Heun / RK4 / AB4, step size $`\Delta t`$ (0.001–0.030, default 0.0042), Compare vs Reference RK4 |
| **Visualization** | Integration speed, trail memory (400–6000 points), filament glow, number of trajectories (1–12), color palette (Velocity, Z-Height, Orbits, Laser) |
| **Phase-Space Layers** | 2D plane projections (XY, XZ, YZ), coordinate chamber & axes, fixed points (O, C⁺, C⁻), 3D velocity vector field, auto-orbit camera |

## Project Structure

```
LICENSE            – MIT license
README.md          – documentation and numerical methods guide
index.html         – page layout and control panel
style.css          – UI styling
lorentz.js         – Lorenz system, ODE integrators, WebGL2 renderer and UI wiring
docs/screenshots/  – rendered WebGL2 preview images
```

## License

Released under the [MIT License](LICENSE).
