(() => {
  "use strict";

  // =========================================================================
  // Minimal 4x4 Matrix & Vector Math Utilities
  // =========================================================================
  const Mat4 = {
    create() {
      return new Float32Array(16);
    },
    perspective(out, fovy, aspect, near, far) {
      const f = 1.0 / Math.tan(fovy * 0.5);
      const nf = 1.0 / (near - far);
      out.fill(0);
      out[0] = f / aspect;
      out[5] = f;
      out[10] = (far + near) * nf;
      out[11] = -1;
      out[14] = 2 * far * near * nf;
      return out;
    },
    lookAt(out, eye, center, up) {
      let zx = eye[0] - center[0];
      let zy = eye[1] - center[1];
      let zz = eye[2] - center[2];
      let len = Math.hypot(zx, zy, zz);
      if (len < 1e-6) {
        zz = 1;
        len = 1;
      }
      zx /= len;
      zy /= len;
      zz /= len;

      let xx = up[1] * zz - up[2] * zy;
      let xy = up[2] * zx - up[0] * zz;
      let xz = up[0] * zy - up[1] * zx;
      len = Math.hypot(xx, xy, xz);
      if (len < 1e-6) {
        xx = 1;
        xy = 0;
        xz = 0;
      } else {
        xx /= len;
        xy /= len;
        xz /= len;
      }

      const yx = zy * xz - zz * xy;
      const yy = zz * xx - zx * xz;
      const yz = zx * xy - zy * xx;

      out[0] = xx;
      out[1] = yx;
      out[2] = zx;
      out[3] = 0;
      out[4] = xy;
      out[5] = yy;
      out[6] = zy;
      out[7] = 0;
      out[8] = xz;
      out[9] = yz;
      out[10] = zz;
      out[11] = 0;
      out[12] = -(xx * eye[0] + xy * eye[1] + xz * eye[2]);
      out[13] = -(yx * eye[0] + yy * eye[1] + yz * eye[2]);
      out[14] = -(zx * eye[0] + zy * eye[1] + zz * eye[2]);
      out[15] = 1;
      return out;
    },
    multiply(out, a, b) {
      for (let col = 0; col < 4; col++) {
        const b0 = b[col * 4];
        const b1 = b[col * 4 + 1];
        const b2 = b[col * 4 + 2];
        const b3 = b[col * 4 + 3];
        out[col * 4] = a[0] * b0 + a[4] * b1 + a[8] * b2 + a[12] * b3;
        out[col * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9] * b2 + a[13] * b3;
        out[col * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
        out[col * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
      }
      return out;
    },
    projectPoint(mvp, x, y, z, width, height) {
      const cx = mvp[0] * x + mvp[4] * y + mvp[8] * z + mvp[12];
      const cy = mvp[1] * x + mvp[5] * y + mvp[9] * z + mvp[13];
      const cz = mvp[2] * x + mvp[6] * y + mvp[10] * z + mvp[14];
      const cw = mvp[3] * x + mvp[7] * y + mvp[11] * z + mvp[15];
      if (cw <= 1e-4) return null;
      const ndcX = cx / cw;
      const ndcY = cy / cw;
      const ndcZ = cz / cw;
      if (ndcZ < -1 || ndcZ > 1) return null;
      return {
        x: (ndcX * 0.5 + 0.5) * width,
        y: (0.5 - ndcY * 0.5) * height,
        depth: ndcZ,
      };
    },
  };

  // =========================================================================
  // Simulation Constants & Presets
  // =========================================================================
  const MAX_TRAJECTORIES = 12;
  const MAX_TRAIL_POINTS = 6000;
  const BUFFER_SLOTS = MAX_TRAIL_POINTS + 1; // +1 duplicate slot for gapless wrap
  const FLOATS_PER_VERTEX = 10; // pos(3), tan(3), side(1), seq(1), speed(1), trajId(1)
  const BYTES_PER_VERTEX = FLOATS_PER_VERTEX * 4;
  const DEFAULT_DT = 0.0042;

  const INTEGRATORS = {
    euler: {
      name: "Forward Euler",
      order: "O(Δt)",
      note: "Forward Euler · 1st-order · 1 eval/step",
    },
    heun: {
      name: "Heun (RK2)",
      order: "O(Δt²)",
      note: "Improved Euler (Heun / RK2) · 2 evals/step",
    },
    rk4: {
      name: "RK4",
      order: "O(Δt⁴)",
      note: "Classic Runge–Kutta · 4 evals/step",
    },
    ab4: {
      name: "Adams–Bashforth 4",
      order: "O(Δt⁴)",
      note: "4-step linear multistep · 1 eval/step",
    },
  };

  const PRESETS = {
    classic: {
      sigma: 10.0,
      rho: 28.0,
      beta: 8 / 3,
      count: 3,
      trailLength: 3800,
      speed: 1.0,
      palette: 0,
      mode: "spread",
      burnIn: 350,
      warmup: 1500,
    },
    butterfly: {
      sigma: 10.0,
      rho: 28.0,
      beta: 8 / 3,
      count: 2,
      trailLength: 4200,
      speed: 1.0,
      palette: 2,
      mode: "butterfly",
      burnIn: 0,
      warmup: 140,
    },
    ensemble: {
      sigma: 10.0,
      rho: 28.0,
      beta: 8 / 3,
      count: 10,
      trailLength: 2400,
      speed: 1.15,
      palette: 0,
      mode: "cloud",
      burnIn: 300,
      warmup: 850,
    },
    periodic: {
      sigma: 10.0,
      rho: 99.96,
      beta: 8 / 3,
      count: 1,
      trailLength: 4800,
      speed: 0.75,
      palette: 1,
      mode: "periodic",
      burnIn: 0,
      warmup: 1600,
    },
    transient: {
      sigma: 10.0,
      rho: 21.0,
      beta: 8 / 3,
      count: 3,
      trailLength: 4500,
      speed: 1.05,
      palette: 1,
      mode: "spread",
      burnIn: 0,
      warmup: 140,
    },
    spiral: {
      sigma: 10.0,
      rho: 14.0,
      beta: 8 / 3,
      count: 4,
      trailLength: 4000,
      speed: 1.0,
      palette: 2,
      mode: "spiral",
      burnIn: 0,
      warmup: 0,
    },
  };

  // =========================================================================
  // Lorenz Dynamical System (Multi-Method ODE Integrator: Euler, Heun, RK4, AB4)
  // =========================================================================
  class LorenzSystem {
    constructor() {
      this.sigma = 10.0;
      this.rho = 28.0;
      this.beta = 8 / 3;
      this.dt = DEFAULT_DT;
      this.method = "rk4";
      this.time = 0;
      this.activeCount = 3;
      this.compareMode = false; // Butterfly Δx=10^-5 mode
      this.compareIntegrator = false; // Selected method vs Reference fine RK4
      this.hasBlowup = false;

      // Bounding chamber (smoothly tracks rho)
      this.bounds = {
        halfX: 25,
        halfY: 30,
        minZ: 0,
        maxZ: 54,
        zCenter: 26,
        scale: 1 / 28,
      };
      this.targetBounds = { ...this.bounds };

      // Preallocate trajectory state records
      this.trajectories = [];
      for (let i = 0; i < MAX_TRAJECTORIES; i++) {
        this.trajectories.push({
          id: i,
          x: 0,
          y: 0,
          z: 0,
          vx: 0,
          vy: 0,
          vz: 0,
          speed: 0,
          count: 0,
          diverged: false,
          abHistory: [], // past derivative vectors for Adams-Bashforth 4
          pending: [], // newly computed vertices awaiting GPU upload
        });
      }

      // Sparkline history buffers
      this.sparkCapacity = 220;
      this.sparkX0 = [];
      this.sparkX1 = [];
      this.sparkFrameSkip = 0;
    }

    computeRK4Next(x, y, z, dt) {
      const s = this.sigma;
      const r = this.rho;
      const b = this.beta;

      const k1x = s * (y - x);
      const k1y = x * (r - z) - y;
      const k1z = x * y - b * z;

      const x2 = x + 0.5 * dt * k1x;
      const y2 = y + 0.5 * dt * k1y;
      const z2 = z + 0.5 * dt * k1z;
      const k2x = s * (y2 - x2);
      const k2y = x2 * (r - z2) - y2;
      const k2z = x2 * y2 - b * z2;

      const x3 = x + 0.5 * dt * k2x;
      const y3 = y + 0.5 * dt * k2y;
      const z3 = z + 0.5 * dt * k2z;
      const k3x = s * (y3 - x3);
      const k3y = x3 * (r - z3) - y3;
      const k3z = x3 * y3 - b * z3;

      const x4 = x + dt * k3x;
      const y4 = y + dt * k3y;
      const z4 = z + dt * k3z;
      const k4x = s * (y4 - x4);
      const k4y = x4 * (r - z4) - y4;
      const k4z = x4 * y4 - b * z4;

      return [
        x + (dt / 6) * (k1x + 2 * k2x + 2 * k3x + k4x),
        y + (dt / 6) * (k1y + 2 * k2y + 2 * k3y + k4y),
        z + (dt / 6) * (k1z + 2 * k2z + 2 * k3z + k4z),
        k1x,
        k1y,
        k1z,
      ];
    }

    clearMultistepHistory() {
      this.hasBlowup = false;
      for (let i = 0; i < MAX_TRAJECTORIES; i++) {
        this.trajectories[i].abHistory.length = 0;
        this.trajectories[i].diverged = false;
      }
    }

    stepTrajectory(traj, dt, method = this.method) {
      if (traj.diverged) return;

      const { x, y, z } = traj;
      const s = this.sigma;
      const r = this.rho;
      const b = this.beta;

      let nx = x;
      let ny = y;
      let nz = z;

      if (method === "euler") {
        // 1st-order Forward (Explicit) Euler: r_{n+1} = r_n + dt * f(r_n)
        const k1x = s * (y - x);
        const k1y = x * (r - z) - y;
        const k1z = x * y - b * z;
        nx = x + dt * k1x;
        ny = y + dt * k1y;
        nz = z + dt * k1z;
      } else if (method === "heun") {
        // 2nd-order Heun's Method (Improved Euler / Explicit RK2)
        const k1x = s * (y - x);
        const k1y = x * (r - z) - y;
        const k1z = x * y - b * z;
        const px = x + dt * k1x;
        const py = y + dt * k1y;
        const pz = z + dt * k1z;
        const k2x = s * (py - px);
        const k2y = px * (r - pz) - py;
        const k2z = px * py - b * pz;
        nx = x + 0.5 * dt * (k1x + k2x);
        ny = y + 0.5 * dt * (k1y + k2y);
        nz = z + 0.5 * dt * (k1z + k2z);
      } else if (method === "ab4") {
        // 4th-order Adams-Bashforth linear multistep (bootstrapped with RK4 for first 3 steps)
        const fx = s * (y - x);
        const fy = x * (r - z) - y;
        const fz = x * y - b * z;
        const hist = traj.abHistory;
        if (hist.length < 3) {
          hist.push([fx, fy, fz]);
          const res = this.computeRK4Next(x, y, z, dt);
          nx = res[0];
          ny = res[1];
          nz = res[2];
        } else {
          const f0 = [fx, fy, fz]; // f_n
          const f1 = hist[hist.length - 1]; // f_{n-1}
          const f2 = hist[hist.length - 2]; // f_{n-2}
          const f3 = hist[hist.length - 3]; // f_{n-3}
          nx = x + (dt / 24) * (55 * f0[0] - 59 * f1[0] + 37 * f2[0] - 9 * f3[0]);
          ny = y + (dt / 24) * (55 * f0[1] - 59 * f1[1] + 37 * f2[1] - 9 * f3[1]);
          nz = z + (dt / 24) * (55 * f0[2] - 59 * f1[2] + 37 * f2[2] - 9 * f3[2]);
          hist.push(f0);
          if (hist.length > 4) hist.shift();
        }
      } else if (method === "ref_rk4") {
        // High-accuracy reference RK4 (4 sub-steps per dt)
        const subDt = dt * 0.25;
        let cx = x,
          cy = y,
          cz = z;
        for (let k = 0; k < 4; k++) {
          const res = this.computeRK4Next(cx, cy, cz, subDt);
          cx = res[0];
          cy = res[1];
          cz = res[2];
        }
        nx = cx;
        ny = cy;
        nz = cz;
      } else {
        // Classic 4th-order Runge-Kutta (RK4)
        const res = this.computeRK4Next(x, y, z, dt);
        nx = res[0];
        ny = res[1];
        nz = res[2];
      }

      // Detect numerical blowup (especially visible in Forward Euler / AB4 at large dt)
      const limit = Math.max(450, this.rho * 14);
      if (
        !Number.isFinite(nx) ||
        !Number.isFinite(ny) ||
        !Number.isFinite(nz) ||
        Math.abs(nx) > limit ||
        Math.abs(ny) > limit ||
        Math.abs(nz) > limit
      ) {
        traj.diverged = true;
        this.hasBlowup = true;
        return;
      }

      traj.x = nx;
      traj.y = ny;
      traj.z = nz;

      const vx = s * (traj.y - traj.x);
      const vy = traj.x * (r - traj.z) - traj.y;
      const vz = traj.x * traj.y - b * traj.z;
      const spd = Math.hypot(vx, vy, vz);

      let tx = 1;
      let ty = 0;
      let tz = 0;
      if (spd > 1e-5) {
        tx = vx / spd;
        ty = vy / spd;
        tz = vz / spd;
      } else {
        const dx = traj.x - x;
        const dy = traj.y - y;
        const dz = traj.z - z;
        const dl = Math.hypot(dx, dy, dz);
        if (dl > 1e-8) {
          tx = dx / dl;
          ty = dy / dl;
          tz = dz / dl;
        }
      }

      traj.vx = vx;
      traj.vy = vy;
      traj.vz = vz;
      traj.speed = spd;

      const speedScale = Math.max(60, this.rho * 5.2);
      const normSpeed = Math.min(1.0, Math.pow(spd / speedScale, 0.72));

      traj.pending.push({
        x: traj.x,
        y: traj.y,
        z: traj.z,
        tx,
        ty,
        tz,
        seq: traj.count,
        speed: normSpeed,
      });
      traj.count++;
    }

    rk4Step(traj, dt) {
      this.stepTrajectory(traj, dt, "rk4");
    }

    updateTargetBounds(immediate = false) {
      const r = Math.max(8, this.rho);
      const b = Math.max(0.5, this.beta);
      const cRad = Math.sqrt(b * Math.max(1, r - 1));
      const halfX = Math.max(18, Math.ceil((cRad * 2.8 + 4) / 5) * 5);
      const halfY = Math.max(22, Math.ceil((cRad * 3.4 + 4) / 5) * 5);
      const maxZ = Math.max(30, Math.ceil((r * 1.9 + 4) / 10) * 10);
      const zCenter = maxZ * 0.48;
      const maxSpan = Math.max(halfX * 2, halfY * 2, maxZ);
      const scale = 1.85 / maxSpan;

      this.targetBounds = { halfX, halfY, minZ: 0, maxZ, zCenter, scale };
      if (immediate) {
        this.bounds = { ...this.targetBounds };
      }
    }

    lerpBounds(alpha) {
      let changed = false;
      for (const k of ["halfX", "halfY", "maxZ", "zCenter", "scale"]) {
        const diff = this.targetBounds[k] - this.bounds[k];
        if (Math.abs(diff) > 1e-4) {
          this.bounds[k] += diff * alpha;
          changed = true;
        } else {
          this.bounds[k] = this.targetBounds[k];
        }
      }
      return changed;
    }

    getEquilibria() {
      const pts = [{ label: "O", x: 0, y: 0, z: 0, kind: "origin" }];
      if (this.rho > 1.001) {
        const c = Math.sqrt(this.beta * (this.rho - 1));
        const z = this.rho - 1;
        pts.push({ label: "C⁺", x: c, y: c, z, kind: "wing" });
        pts.push({ label: "C⁻", x: -c, y: -c, z, kind: "wing" });
      }
      return pts;
    }

    seedTrajectories(mode = "spread", warmupSteps = 0, burnInSteps = 0) {
      this.time = 0;
      this.hasBlowup = false;
      this.sparkX0.length = 0;
      this.sparkX1.length = 0;
      this.compareMode = mode === "butterfly";
      this.compareIntegrator = mode === "compare_integrator";
      this.updateTargetBounds(true);

      const baseZ = Math.max(8, this.rho * 0.72);

      // Find a nice point already on the attractor for comparison/periodic modes
      let bx = 1.0,
        by = 1.0,
        bz = baseZ;
      if (mode === "butterfly" || mode === "compare_integrator") {
        const dummy = {
          x: 1.5,
          y: 1.5,
          z: baseZ,
          id: 0,
          count: 0,
          diverged: false,
          abHistory: [],
          pending: [],
        };
        for (let s = 0; s < 650; s++) this.rk4Step(dummy, DEFAULT_DT);
        bx = dummy.x;
        by = dummy.y;
        bz = dummy.z;
      } else if (mode === "periodic") {
        const dummy = {
          x: 10.0,
          y: 12.0,
          z: this.rho - 1,
          id: 0,
          count: 0,
          diverged: false,
          abHistory: [],
          pending: [],
        };
        for (let s = 0; s < 1600; s++) this.rk4Step(dummy, DEFAULT_DT);
        bx = dummy.x;
        by = dummy.y;
        bz = dummy.z;
      }

      for (let i = 0; i < MAX_TRAJECTORIES; i++) {
        const t = this.trajectories[i];
        t.count = 0;
        t.diverged = false;
        t.abHistory.length = 0;
        t.pending.length = 0;

        if (mode === "compare_integrator") {
          // Exact same initial condition for method vs reference RK4!
          t.x = bx;
          t.y = by;
          t.z = bz;
        } else if (mode === "butterfly") {
          // Twin trajectories separated by 1e-5 in x
          const eps = i === 0 ? 0 : i === 1 ? 1e-5 : i * 1e-4;
          t.x = bx + eps;
          t.y = by;
          t.z = bz;
        } else if (mode === "periodic") {
          t.x = bx + i * 0.15;
          t.y = by;
          t.z = bz;
        } else if (mode === "cloud") {
          const angle = (i / MAX_TRAJECTORIES) * Math.PI * 2;
          const rad = 4.5 + (i % 3) * 3.0;
          t.x = Math.cos(angle) * rad;
          t.y = Math.sin(angle) * rad;
          t.z = baseZ + Math.sin(angle * 2) * 5;
        } else if (mode === "spiral") {
          const angle = (i / Math.max(1, this.activeCount)) * Math.PI * 2 + 0.4;
          t.x = Math.cos(angle) * 14;
          t.y = Math.sin(angle) * 14;
          t.z = 4 + i * 5;
        } else {
          // Spread cleanly across both wings
          const presetsInit = [
            [1.1, 1.0, baseZ],
            [-6.5, -5.2, baseZ + 4],
            [8.2, -3.5, baseZ - 5],
            [-2.5, 7.5, baseZ + 2],
          ];
          if (i < presetsInit.length) {
            [t.x, t.y, t.z] = presetsInit[i];
          } else {
            const a = i * 2.39996;
            t.x = Math.cos(a) * 9;
            t.y = Math.sin(a) * 9;
            t.z = baseZ + ((i % 5) - 2) * 3;
          }
        }

        // Silent burn-in onto the strange attractor manifold using RK4
        if (burnInSteps > 0) {
          for (let b = 0; b < burnInSteps; b++) {
            this.rk4Step(t, DEFAULT_DT);
          }
          t.count = 0;
          t.abHistory.length = 0;
          t.pending.length = 0;
        }

        // Push initial point
        this.rk4Step(t, 1e-7);
        t.abHistory.length = 0;
      }

      if (warmupSteps > 0) {
        // Scale warmup steps inversely with dt so initial trail covers consistent physical time
        const scaledWarmup = Math.max(
          10,
          Math.min(2200, Math.round((warmupSteps * DEFAULT_DT) / this.dt))
        );
        this.advance(scaledWarmup, this.dt);
      }
    }

    splitFromPrimary() {
      const p0 = this.trajectories[0];
      const p1 = this.trajectories[1];
      this.activeCount = 2;
      this.compareMode = true;
      this.compareIntegrator = false;
      this.hasBlowup = false;
      this.time = 0;
      this.sparkX0.length = 0;
      this.sparkX1.length = 0;

      const sx = p0.diverged ? 1.5 : p0.x;
      const sy = p0.diverged ? 1.5 : p0.y;
      const sz = p0.diverged ? Math.max(10, this.rho * 0.72) : p0.z;

      for (let i = 0; i < MAX_TRAJECTORIES; i++) {
        const t = this.trajectories[i];
        t.count = 0;
        t.diverged = false;
        t.abHistory.length = 0;
        t.pending.length = 0;
      }
      p0.x = sx;
      p0.y = sy;
      p0.z = sz;
      p1.x = sx + 1e-5;
      p1.y = sy;
      p1.z = sz;
      this.rk4Step(p0, 1e-7);
      this.rk4Step(p1, 1e-7);
      p0.abHistory.length = 0;
      p1.abHistory.length = 0;
    }

    advance(steps, dt = this.dt) {
      const sparkInterval = Math.max(1, Math.round(0.021 / dt));
      for (let s = 0; s < steps; s++) {
        for (let i = 0; i < this.activeCount; i++) {
          const method =
            this.compareIntegrator && i === 1 ? "ref_rk4" : this.method;
          this.stepTrajectory(this.trajectories[i], dt, method);
        }
        this.time += dt;

        this.sparkFrameSkip++;
        if (this.sparkFrameSkip >= sparkInterval) {
          this.sparkFrameSkip = 0;
          if (!this.trajectories[0].diverged) {
            this.sparkX0.push(this.trajectories[0].x);
            if (this.sparkX0.length > this.sparkCapacity) this.sparkX0.shift();
          }
          if (this.activeCount >= 2 && !this.trajectories[1].diverged) {
            this.sparkX1.push(this.trajectories[1].x);
            if (this.sparkX1.length > this.sparkCapacity) this.sparkX1.shift();
          }
        }
      }
    }

    isDualCompare() {
      return this.compareMode || this.compareIntegrator;
    }

    getDivergenceLog10() {
      if (this.activeCount < 2) return null;
      const a = this.trajectories[0];
      const b = this.trajectories[1];
      if (a.diverged || b.diverged) return Infinity;
      const dist = Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
      return Math.log10(Math.max(1e-12, dist));
    }
  }

  // =========================================================================
  // WebGL2 Phase Space Renderer
  // =========================================================================
  class PhaseSpaceRenderer {
    constructor(canvas, system) {
      this.canvas = canvas;
      this.system = system;
      const gl = canvas.getContext("webgl2", {
        antialias: true,
        alpha: true,
        powerPreference: "high-performance",
      });
      if (!gl) {
        throw new Error("WebGL2 context unavailable");
      }
      this.gl = gl;
      this.width = 1;
      this.height = 1;
      this.dpr = Math.min(window.devicePixelRatio || 1, 2);

      // Visual settings
      this.palette = 0;
      this.trailLength = 3600;
      this.glowScale = 1.0;
      this.showProjections = true;
      this.showBox = true;
      this.showEquilibria = true;
      this.showField = false;

      // Scratch staging buffer for batched sub-data uploads
      this.uploadScratch = new Float32Array(256 * 2 * FLOATS_PER_VERTEX);

      this.initShaders();
      this.initTrajectoryBuffers();
      this.initHeadBuffer();
      this.initChamberBuffers();
      this.initFieldBuffers();
      this.rebuildChamberGeometry();
      this.rebuildFieldGeometry();
    }

    compileShader(type, source) {
      const gl = this.gl;
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
        const log = gl.getShaderInfoLog(shader);
        gl.deleteShader(shader);
        throw new Error(`Shader compile error: ${log}`);
      }
      return shader;
    }

    createProgram(vsSrc, fsSrc) {
      const gl = this.gl;
      const vs = this.compileShader(gl.VERTEX_SHADER, vsSrc);
      const fs = this.compileShader(gl.FRAGMENT_SHADER, fsSrc);
      const prog = gl.createProgram();
      gl.attachShader(prog, vs);
      gl.attachShader(prog, fs);
      gl.linkProgram(prog);
      if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
        const log = gl.getProgramInfoLog(prog);
        gl.deleteProgram(prog);
        throw new Error(`Program link error: ${log}`);
      }
      gl.deleteShader(vs);
      gl.deleteShader(fs);
      return prog;
    }

    initShaders() {
      const gl = this.gl;

      // 1. Luminous Ribbon Trail Shader (supports 3D & orthogonal wall projections)
      const ribbonVS = `#version 300 es
        precision highp float;
        precision highp int;

        layout(location = 0) in vec3 aPos;
        layout(location = 1) in vec3 aTan;
        layout(location = 2) in float aSide;
        layout(location = 3) in float aSeq;
        layout(location = 4) in float aSpeed;
        layout(location = 5) in float aTrajId;

        uniform mat4 uVP;
        uniform vec2 uResolution;
        uniform float uCurrentSeq;
        uniform float uTrailLength;
        uniform float uBaseWidth;
        uniform int uPlane; // 0=3D, 1=XY floor, 2=XZ back, 3=YZ side
        uniform vec4 uBoxBounds; // halfX, halfY, minZ, maxZ
        uniform vec2 uTransform; // zCenter, scale

        out float vEdge;
        out float vAge;
        out float vSpeed;
        out float vZNorm;
        out float vTrajId;

        vec3 mathToWorld(vec3 p) {
          return vec3(p.x, p.z - uTransform.x, p.y) * uTransform.y;
        }

        void main() {
          float age = (uCurrentSeq - aSeq) / max(1.0, uTrailLength);
          vAge = age;
          vEdge = aSide;
          vSpeed = aSpeed;
          vZNorm = clamp((aPos.z - uBoxBounds.z) / max(1.0, uBoxBounds.w - uBoxBounds.z), 0.0, 1.0);
          vTrajId = aTrajId;

          if (age > 1.05 || age < -0.02) {
            gl_Position = vec4(0.0, 0.0, 2.0, 1.0);
            return;
          }

          vec3 p = aPos;
          vec3 t = aTan;

          if (uPlane == 1) {
            p.z = uBoxBounds.z;
            t.z = 0.0;
          } else if (uPlane == 2) {
            p.y = -uBoxBounds.y;
            t.y = 0.0;
          } else if (uPlane == 3) {
            p.x = -uBoxBounds.x;
            t.x = 0.0;
          }

          float tLen = length(t);
          if (tLen > 1e-4) {
            t /= tLen;
          } else {
            t = vec3(1.0, 0.0, 0.0);
          }

          vec3 wp = mathToWorld(p);
          vec3 wpNext = mathToWorld(p + t * 0.25);

          vec4 clipP = uVP * vec4(wp, 1.0);
          vec4 clipNext = uVP * vec4(wpNext, 1.0);

          float wP = clipP.w >= 0.0 ? max(clipP.w, 1e-4) : min(clipP.w, -1e-4);
          float wN = clipNext.w >= 0.0 ? max(clipNext.w, 1e-4) : min(clipNext.w, -1e-4);
          vec2 ndcP = clipP.xy / wP;
          vec2 ndcNext = clipNext.xy / wN;
          vec2 screenDir = (ndcNext - ndcP) * uResolution;
          float sdLen = length(screenDir);
          vec2 dir = sdLen > 1e-4 ? (screenDir / sdLen) : vec2(1.0, 0.0);
          vec2 perp = vec2(-dir.y, dir.x);

          float life = clamp(1.0 - age, 0.0, 1.0);
          float taper = mix(0.24, 1.0, pow(life, 0.55));
          float headFlare = 1.0 + 0.55 * exp(-max(age, 0.0) * 60.0);
          float halfWidthPx = age > 1.01 ? 0.0 : (uBaseWidth * taper * headFlare);

          vec2 offsetNdc = perp * aSide * halfWidthPx * (2.0 / uResolution);
          clipP.xy += offsetNdc * clipP.w;
          gl_Position = clipP;
        }
      `;

      const ribbonFS = `#version 300 es
        precision highp float;
        precision highp int;

        in float vEdge;
        in float vAge;
        in float vSpeed;
        in float vZNorm;
        in float vTrajId;

        uniform int uPalette;
        uniform int uPlane;
        uniform float uOpacity;

        out vec4 fragColor;

        vec3 plasmaPalette(float t) {
          // Deep indigo -> electric cyan -> luminous magenta -> incandescent amber
          vec3 c0 = vec3(0.18, 0.26, 0.92);
          vec3 c1 = vec3(0.12, 0.88, 1.00);
          vec3 c2 = vec3(0.86, 0.28, 0.98);
          vec3 c3 = vec3(1.00, 0.68, 0.28);
          if (t < 0.35) return mix(c0, c1, t / 0.35);
          if (t < 0.72) return mix(c1, c2, (t - 0.35) / 0.37);
          return mix(c2, c3, (t - 0.72) / 0.28);
        }

        vec3 thermalZPalette(float t) {
          vec3 c0 = vec3(0.14, 0.30, 0.78);
          vec3 c1 = vec3(0.08, 0.85, 0.76);
          vec3 c2 = vec3(0.98, 0.78, 0.24);
          vec3 c3 = vec3(1.00, 0.32, 0.48);
          if (t < 0.36) return mix(c0, c1, t / 0.36);
          if (t < 0.70) return mix(c1, c2, (t - 0.36) / 0.34);
          return mix(c2, c3, (t - 0.70) / 0.30);
        }

        vec3 orbitPalette(int idx) {
          int m = idx % 12;
          if (m == 0) return vec3(0.22, 0.92, 1.00); // Electric cyan
          if (m == 1) return vec3(1.00, 0.42, 0.28); // Warm coral-amber
          if (m == 2) return vec3(0.76, 0.42, 1.00); // Orchid violet
          if (m == 3) return vec3(0.20, 0.96, 0.66); // Mint emerald
          if (m == 4) return vec3(1.00, 0.80, 0.25); // Solar gold
          if (m == 5) return vec3(1.00, 0.32, 0.68); // Neon rose
          if (m == 6) return vec3(0.40, 0.65, 1.00); // Periwinkle
          if (m == 7) return vec3(0.68, 0.98, 0.32); // Lime plasma
          if (m == 8) return vec3(0.25, 0.85, 0.90);
          if (m == 9) return vec3(0.98, 0.56, 0.42);
          if (m == 10) return vec3(0.84, 0.58, 1.00);
          return vec3(0.95, 0.88, 0.50);
        }

        void main() {
          if (vAge > 1.0 || vAge < 0.0) discard;

          float d = abs(vEdge);
          float core = exp(-d * d * 20.0);
          float halo = exp(-d * d * 3.4) * 0.42;
          float shape = core + halo;

          float life = pow(clamp(1.0 - vAge, 0.0, 1.0), 1.3);
          float headHot = exp(-vAge * 55.0);

          vec3 col;
          if (uPalette == 0) {
            col = plasmaPalette(clamp(vSpeed, 0.0, 1.0));
          } else if (uPalette == 1) {
            col = thermalZPalette(vZNorm);
          } else if (uPalette == 2) {
            vec3 base = orbitPalette(int(vTrajId + 0.5));
            col = mix(base * 0.72, base * 1.18, clamp(vSpeed, 0.0, 1.0));
          } else {
            col = mix(vec3(0.24, 0.62, 0.98), vec3(0.84, 0.97, 1.0), clamp(vSpeed, 0.0, 1.0));
          }

          if (uPlane > 0) {
            // Subtle orthogonal phase-space shadow projection
            col = mix(col, vec3(0.35, 0.68, 0.95), 0.35);
            float alpha = shape * life * uOpacity;
            fragColor = vec4(col * alpha, alpha);
          } else {
            // Incandescent hot core + subtle white boost near trajectory head
            col = mix(col, vec3(1.0, 0.98, 0.96), clamp(core * 0.35 + headHot * 0.55, 0.0, 0.85));
            float alpha = shape * life * uOpacity;
            fragColor = vec4(col * (0.85 + 0.65 * core + 0.5 * headHot) * alpha, alpha);
          }
        }
      `;

      this.ribbonProg = this.createProgram(ribbonVS, ribbonFS);
      this.ribbonLoc = {
        uVP: gl.getUniformLocation(this.ribbonProg, "uVP"),
        uResolution: gl.getUniformLocation(this.ribbonProg, "uResolution"),
        uCurrentSeq: gl.getUniformLocation(this.ribbonProg, "uCurrentSeq"),
        uTrailLength: gl.getUniformLocation(this.ribbonProg, "uTrailLength"),
        uBaseWidth: gl.getUniformLocation(this.ribbonProg, "uBaseWidth"),
        uPlane: gl.getUniformLocation(this.ribbonProg, "uPlane"),
        uBoxBounds: gl.getUniformLocation(this.ribbonProg, "uBoxBounds"),
        uTransform: gl.getUniformLocation(this.ribbonProg, "uTransform"),
        uPalette: gl.getUniformLocation(this.ribbonProg, "uPalette"),
        uOpacity: gl.getUniformLocation(this.ribbonProg, "uOpacity"),
      };

      // 2. Glowing Particle Head & Equilibrium Marker Shader
      const pointVS = `#version 300 es
        precision highp float;

        layout(location = 0) in vec3 aPos;
        layout(location = 1) in vec3 aColor;
        layout(location = 2) in float aSize;

        uniform mat4 uVP;
        uniform vec2 uTransform;
        uniform float uDpr;

        out vec3 vColor;

        void main() {
          vec3 wp = vec3(aPos.x, aPos.z - uTransform.x, aPos.y) * uTransform.y;
          vec4 clip = uVP * vec4(wp, 1.0);
          gl_Position = clip;
          float distScale = clamp(3.2 / max(clip.w, 0.5), 0.55, 1.8);
          gl_PointSize = aSize * uDpr * distScale;
          vColor = aColor;
        }
      `;

      const pointFS = `#version 300 es
        precision highp float;
        precision highp int;

        in vec3 vColor;
        uniform int uRingMode; // 0 = glowing orb, 1 = crisp equilibrium ring+core
        out vec4 fragColor;

        void main() {
          vec2 uv = gl_PointCoord * 2.0 - 1.0;
          float r = length(uv);
          if (r > 1.0) discard;

          if (uRingMode == 1) {
            float core = exp(-r * r * 28.0);
            float ring = exp(-pow((r - 0.56) * 8.5, 2.0)) * 0.85;
            float glow = exp(-r * r * 4.5) * 0.35;
            float a = clamp(core + ring + glow, 0.0, 1.0);
            vec3 c = mix(vColor, vec3(1.0), core * 0.75);
            fragColor = vec4(c * a, a);
          } else {
            float core = exp(-r * r * 18.0);
            float halo = exp(-r * r * 3.8) * 0.58;
            float a = clamp(core + halo, 0.0, 1.0);
            vec3 c = mix(vColor, vec3(1.0, 0.99, 0.96), core * 0.85);
            fragColor = vec4(c * a, a);
          }
        }
      `;

      this.pointProg = this.createProgram(pointVS, pointFS);
      this.pointLoc = {
        uVP: gl.getUniformLocation(this.pointProg, "uVP"),
        uTransform: gl.getUniformLocation(this.pointProg, "uTransform"),
        uDpr: gl.getUniformLocation(this.pointProg, "uDpr"),
        uRingMode: gl.getUniformLocation(this.pointProg, "uRingMode"),
      };

      // 3. Simple Colored Lines Shader (3D Coordinate Chamber & Vector Field)
      const lineVS = `#version 300 es
        precision highp float;

        layout(location = 0) in vec3 aPos;
        layout(location = 1) in vec4 aColor;

        uniform mat4 uVP;
        uniform vec2 uTransform;

        out vec4 vColor;

        void main() {
          vec3 wp = vec3(aPos.x, aPos.z - uTransform.x, aPos.y) * uTransform.y;
          gl_Position = uVP * vec4(wp, 1.0);
          vColor = aColor;
        }
      `;

      const lineFS = `#version 300 es
        precision highp float;
        in vec4 vColor;
        out vec4 fragColor;
        void main() {
          fragColor = vColor;
        }
      `;

      this.lineProg = this.createProgram(lineVS, lineFS);
      this.lineLoc = {
        uVP: gl.getUniformLocation(this.lineProg, "uVP"),
        uTransform: gl.getUniformLocation(this.lineProg, "uTransform"),
      };
    }

    initTrajectoryBuffers() {
      const gl = this.gl;
      this.trajGPUs = [];

      for (let i = 0; i < MAX_TRAJECTORIES; i++) {
        const vao = gl.createVertexArray();
        const vbo = gl.createBuffer();
        gl.bindVertexArray(vao);
        gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
        gl.bufferData(
          gl.ARRAY_BUFFER,
          BUFFER_SLOTS * 2 * BYTES_PER_VERTEX,
          gl.DYNAMIC_DRAW
        );

        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 3, gl.FLOAT, false, BYTES_PER_VERTEX, 0);
        gl.enableVertexAttribArray(1);
        gl.vertexAttribPointer(1, 3, gl.FLOAT, false, BYTES_PER_VERTEX, 12);
        gl.enableVertexAttribArray(2);
        gl.vertexAttribPointer(2, 1, gl.FLOAT, false, BYTES_PER_VERTEX, 24);
        gl.enableVertexAttribArray(3);
        gl.vertexAttribPointer(3, 1, gl.FLOAT, false, BYTES_PER_VERTEX, 28);
        gl.enableVertexAttribArray(4);
        gl.vertexAttribPointer(4, 1, gl.FLOAT, false, BYTES_PER_VERTEX, 32);
        gl.enableVertexAttribArray(5);
        gl.vertexAttribPointer(5, 1, gl.FLOAT, false, BYTES_PER_VERTEX, 36);

        this.trajGPUs.push({ vao, vbo });
      }
      gl.bindVertexArray(null);
    }

    initHeadBuffer() {
      const gl = this.gl;
      this.headData = new Float32Array(MAX_TRAJECTORIES * 7);
      this.headVao = gl.createVertexArray();
      this.headVbo = gl.createBuffer();
      gl.bindVertexArray(this.headVao);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.headVbo);
      gl.bufferData(gl.ARRAY_BUFFER, this.headData.byteLength, gl.DYNAMIC_DRAW);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 28, 0);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 28, 12);
      gl.enableVertexAttribArray(2);
      gl.vertexAttribPointer(2, 1, gl.FLOAT, false, 28, 24);

      // Separate small buffer for equilibrium markers (up to 3)
      this.eqData = new Float32Array(3 * 7);
      this.eqVao = gl.createVertexArray();
      this.eqVbo = gl.createBuffer();
      gl.bindVertexArray(this.eqVao);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.eqVbo);
      gl.bufferData(gl.ARRAY_BUFFER, this.eqData.byteLength, gl.DYNAMIC_DRAW);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 28, 0);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 28, 12);
      gl.enableVertexAttribArray(2);
      gl.vertexAttribPointer(2, 1, gl.FLOAT, false, 28, 24);

      gl.bindVertexArray(null);
    }

    initChamberBuffers() {
      const gl = this.gl;
      this.chamberVao = gl.createVertexArray();
      this.chamberVbo = gl.createBuffer();
      this.chamberVertexCount = 0;

      gl.bindVertexArray(this.chamberVao);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.chamberVbo);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 28, 0);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 28, 12);
      gl.bindVertexArray(null);
    }

    initFieldBuffers() {
      const gl = this.gl;
      this.fieldVao = gl.createVertexArray();
      this.fieldVbo = gl.createBuffer();
      this.fieldVertexCount = 0;

      gl.bindVertexArray(this.fieldVao);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.fieldVbo);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 28, 0);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 28, 12);
      gl.bindVertexArray(null);
    }

    rebuildChamberGeometry() {
      const gl = this.gl;
      const { halfX, halfY, minZ, maxZ } = this.system.bounds;
      const verts = [];

      const pushLine = (x1, y1, z1, x2, y2, z2, r, g, b, a) => {
        verts.push(x1, y1, z1, r, g, b, a, x2, y2, z2, r, g, b, a);
      };

      // Choose clean grid step
      const step = halfX > 36 ? 15 : 10;

      // Floor grid (XY plane at z = minZ)
      for (let x = -Math.floor(halfX / step) * step; x <= halfX; x += step) {
        const isZero = Math.abs(x) < 1e-3;
        pushLine(
          x, -halfY, minZ,
          x, halfY, minZ,
          0.35, 0.52, 0.85, isZero ? 0.24 : 0.095
        );
      }
      for (let y = -Math.floor(halfY / step) * step; y <= halfY; y += step) {
        const isZero = Math.abs(y) < 1e-3;
        pushLine(
          -halfX, y, minZ,
          halfX, y, minZ,
          0.35, 0.52, 0.85, isZero ? 0.24 : 0.095
        );
      }

      // Back wall subtle grid (XZ at y = -halfY)
      for (let z = step; z < maxZ; z += step) {
        pushLine(-halfX, -halfY, z, halfX, -halfY, z, 0.34, 0.5, 0.85, 0.06);
        pushLine(-halfX, -halfY, z, -halfX, halfY, z, 0.34, 0.5, 0.85, 0.06);
      }
      for (let x = -Math.floor(halfX / step) * step; x <= halfX; x += step) {
        const isZero = Math.abs(x) < 1e-3;
        pushLine(x, -halfY, minZ, x, -halfY, maxZ, 0.34, 0.5, 0.85, isZero ? 0.14 : 0.05);
      }
      for (let y = -Math.floor(halfY / step) * step; y <= halfY; y += step) {
        const isZero = Math.abs(y) < 1e-3;
        pushLine(-halfX, y, minZ, -halfX, y, maxZ, 0.34, 0.5, 0.85, isZero ? 0.14 : 0.05);
      }

      // Bounding box wireframe edges
      const er = 0.45, eg = 0.64, eb = 0.96, ea = 0.2;
      // Bottom rectangle
      pushLine(-halfX, -halfY, minZ, halfX, -halfY, minZ, er, eg, eb, ea);
      pushLine(halfX, -halfY, minZ, halfX, halfY, minZ, er, eg, eb, ea);
      pushLine(halfX, halfY, minZ, -halfX, halfY, minZ, er, eg, eb, ea);
      pushLine(-halfX, halfY, minZ, -halfX, -halfY, minZ, er, eg, eb, ea);
      // Top rectangle (fainter)
      pushLine(-halfX, -halfY, maxZ, halfX, -halfY, maxZ, er, eg, eb, ea * 0.6);
      pushLine(halfX, -halfY, maxZ, halfX, halfY, maxZ, er, eg, eb, ea * 0.38);
      pushLine(halfX, halfY, maxZ, -halfX, halfY, maxZ, er, eg, eb, ea * 0.38);
      pushLine(-halfX, halfY, maxZ, -halfX, -halfY, maxZ, er, eg, eb, ea * 0.6);
      // Vertical pillars
      pushLine(-halfX, -halfY, minZ, -halfX, -halfY, maxZ, er, eg, eb, ea * 1.1);
      pushLine(halfX, -halfY, minZ, halfX, -halfY, maxZ, er, eg, eb, ea * 0.7);
      pushLine(-halfX, halfY, minZ, -halfX, halfY, maxZ, er, eg, eb, ea * 0.7);
      pushLine(halfX, halfY, minZ, halfX, halfY, maxZ, er, eg, eb, ea * 0.32);

      // Highlighted coordinate axes from corner (-halfX, -halfY, minZ)
      pushLine(-halfX, -halfY, minZ, halfX, -halfY, minZ, 0.22, 0.9, 1.0, 0.55); // X
      pushLine(-halfX, -halfY, minZ, -halfX, halfY, minZ, 0.72, 0.45, 1.0, 0.55); // Y
      pushLine(-halfX, -halfY, minZ, -halfX, -halfY, maxZ, 1.0, 0.65, 0.28, 0.55); // Z

      const data = new Float32Array(verts);
      this.chamberVertexCount = data.length / 7;
      gl.bindBuffer(gl.ARRAY_BUFFER, this.chamberVbo);
      gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    }

    rebuildFieldGeometry() {
      const gl = this.gl;
      const { halfX, halfY, minZ, maxZ } = this.system.bounds;
      const { sigma, rho, beta } = this.system;
      const nx = 7;
      const ny = 7;
      const nz = 6;
      const verts = [];
      const arrowLen = Math.min(halfX, halfY) * 0.17;

      for (let ix = 0; ix < nx; ix++) {
        const fx = nx === 1 ? 0 : (ix / (nx - 1)) * 2 - 1;
        const x = fx * halfX * 0.82;
        for (let iy = 0; iy < ny; iy++) {
          const fy = ny === 1 ? 0 : (iy / (ny - 1)) * 2 - 1;
          const y = fy * halfY * 0.82;
          for (let iz = 0; iz < nz; iz++) {
            const fz = (iz + 0.5) / nz;
            const z = minZ + fz * (maxZ - minZ) * 0.92;

            const vx = sigma * (y - x);
            const vy = x * (rho - z) - y;
            const vz = x * y - beta * z;
            const mag = Math.hypot(vx, vy, vz);
            if (mag < 1e-4) continue;

            const scale = arrowLen * Math.min(1.15, 0.35 + Math.log10(1 + mag) * 0.34);
            const dx = (vx / mag) * scale;
            const dy = (vy / mag) * scale;
            const dz = (vz / mag) * scale;

            const intensity = Math.min(1.0, mag / (rho * 6.5));
            // Tail (subtle cool slate) -> Head (bright cyan/violet)
            verts.push(
              x - dx * 0.35, y - dy * 0.35, z - dz * 0.35,
              0.25, 0.42, 0.78, 0.08,
              x + dx * 0.65, y + dy * 0.65, z + dz * 0.65,
              0.22 + intensity * 0.65, 0.82 - intensity * 0.3, 1.0, 0.34 + intensity * 0.22
            );
          }
        }
      }

      const data = new Float32Array(verts);
      this.fieldVertexCount = data.length / 7;
      gl.bindBuffer(gl.ARRAY_BUFFER, this.fieldVbo);
      gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
    }

    uploadPendingVertices() {
      const gl = this.gl;
      for (let i = 0; i < this.system.activeCount; i++) {
        const traj = this.system.trajectories[i];
        const pending = traj.pending;
        if (pending.length === 0) continue;

        const gpu = this.trajGPUs[i];
        gl.bindBuffer(gl.ARRAY_BUFFER, gpu.vbo);

        // Batch contiguous runs into scratch buffer
        let runStartSlot = -1;
        let runCount = 0;

        const flushRun = () => {
          if (runCount === 0) return;
          const byteOffset = runStartSlot * 2 * BYTES_PER_VERTEX;
          const floatCount = runCount * 2 * FLOATS_PER_VERTEX;
          gl.bufferSubData(
            gl.ARRAY_BUFFER,
            byteOffset,
            this.uploadScratch.subarray(0, floatCount)
          );
          runCount = 0;
          runStartSlot = -1;
        };

        const writePointToScratch = (offsetFloats, pt) => {
          // Vertex 0: side = -1
          this.uploadScratch[offsetFloats] = pt.x;
          this.uploadScratch[offsetFloats + 1] = pt.y;
          this.uploadScratch[offsetFloats + 2] = pt.z;
          this.uploadScratch[offsetFloats + 3] = pt.tx;
          this.uploadScratch[offsetFloats + 4] = pt.ty;
          this.uploadScratch[offsetFloats + 5] = pt.tz;
          this.uploadScratch[offsetFloats + 6] = -1.0;
          this.uploadScratch[offsetFloats + 7] = pt.seq;
          this.uploadScratch[offsetFloats + 8] = pt.speed;
          this.uploadScratch[offsetFloats + 9] = i;

          // Vertex 1: side = +1
          const o2 = offsetFloats + FLOATS_PER_VERTEX;
          this.uploadScratch[o2] = pt.x;
          this.uploadScratch[o2 + 1] = pt.y;
          this.uploadScratch[o2 + 2] = pt.z;
          this.uploadScratch[o2 + 3] = pt.tx;
          this.uploadScratch[o2 + 4] = pt.ty;
          this.uploadScratch[o2 + 5] = pt.tz;
          this.uploadScratch[o2 + 6] = 1.0;
          this.uploadScratch[o2 + 7] = pt.seq;
          this.uploadScratch[o2 + 8] = pt.speed;
          this.uploadScratch[o2 + 9] = i;
        };

        for (let k = 0; k < pending.length; k++) {
          const pt = pending[k];
          const slot = pt.seq % MAX_TRAIL_POINTS;

          if (
            runCount > 0 &&
            (slot !== runStartSlot + runCount || runCount >= 250)
          ) {
            flushRun();
          }

          if (runCount === 0) {
            runStartSlot = slot;
          }
          writePointToScratch(runCount * 2 * FLOATS_PER_VERTEX, pt);
          runCount++;

          // Duplicate wrap vertex at slot MAX_TRAIL_POINTS whenever wrapping to slot 0
          if (slot === 0 && pt.seq >= MAX_TRAIL_POINTS) {
            flushRun();
            writePointToScratch(0, pt);
            gl.bufferSubData(
              gl.ARRAY_BUFFER,
              MAX_TRAIL_POINTS * 2 * BYTES_PER_VERTEX,
              this.uploadScratch.subarray(0, 2 * FLOATS_PER_VERTEX)
            );
          }
        }
        flushRun();
        pending.length = 0;
      }
    }

    drawTrajectoryStrip(traj, gpu) {
      const gl = this.gl;
      const count = traj.count;
      if (count <= 1) return;

      gl.bindVertexArray(gpu.vao);
      gl.uniform1f(this.ribbonLoc.uCurrentSeq, count - 1);

      if (count <= MAX_TRAIL_POINTS) {
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, count * 2);
      } else {
        const oldestSlot = count % MAX_TRAIL_POINTS;
        if (oldestSlot === 0) {
          gl.drawArrays(gl.TRIANGLE_STRIP, 0, MAX_TRAIL_POINTS * 2);
        } else {
          const strip1Slots = MAX_TRAIL_POINTS - oldestSlot + 1;
          if (strip1Slots >= 2) {
            gl.drawArrays(gl.TRIANGLE_STRIP, oldestSlot * 2, strip1Slots * 2);
          }
          const lastSlot = (count - 1) % MAX_TRAIL_POINTS;
          if (lastSlot >= 1) {
            gl.drawArrays(gl.TRIANGLE_STRIP, 0, (lastSlot + 1) * 2);
          }
        }
      }
    }

    getHeadColor(trajIndex) {
      const orbitColors = [
        [0.35, 0.95, 1.0],
        [1.0, 0.48, 0.34],
        [0.82, 0.52, 1.0],
        [0.28, 0.98, 0.72],
        [1.0, 0.85, 0.35],
        [1.0, 0.42, 0.74],
      ];
      if (this.palette === 2) {
        return orbitColors[trajIndex % orbitColors.length];
      }
      if (this.palette === 3) {
        return [0.85, 0.97, 1.0];
      }
      if (this.palette === 1) {
        return [1.0, 0.84, 0.42];
      }
      return [0.75, 0.95, 1.0];
    }

    resize(cssWidth, cssHeight) {
      this.dpr = Math.min(window.devicePixelRatio || 1, 2);
      this.width = Math.max(1, Math.floor(cssWidth * this.dpr));
      this.height = Math.max(1, Math.floor(cssHeight * this.dpr));
      this.canvas.width = this.width;
      this.canvas.height = this.height;
      this.gl.viewport(0, 0, this.width, this.height);
    }

    render(vpMatrix) {
      const gl = this.gl;
      this.uploadPendingVertices();

      gl.clearColor(0, 0, 0, 0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.disable(gl.DEPTH_TEST);
      gl.enable(gl.BLEND);

      const { halfX, halfY, minZ, maxZ, zCenter, scale } = this.system.bounds;

      // 1. Coordinate Chamber & Grid (normal alpha blending)
      if (this.showBox && this.chamberVertexCount > 0) {
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        gl.useProgram(this.lineProg);
        gl.uniformMatrix4fv(this.lineLoc.uVP, false, vpMatrix);
        gl.uniform2f(this.lineLoc.uTransform, zCenter, scale);
        gl.bindVertexArray(this.chamberVao);
        gl.drawArrays(gl.LINES, 0, this.chamberVertexCount);
      }

      // 2. 3D Velocity Vector Field (optional)
      if (this.showField && this.fieldVertexCount > 0) {
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE);
        gl.useProgram(this.lineProg);
        gl.uniformMatrix4fv(this.lineLoc.uVP, false, vpMatrix);
        gl.uniform2f(this.lineLoc.uTransform, zCenter, scale);
        gl.bindVertexArray(this.fieldVao);
        gl.drawArrays(gl.LINES, 0, this.fieldVertexCount);
      }

      // 3. Trajectories & Orthogonal 2D Projections (additive luminous blending!)
      gl.blendFunc(gl.ONE, gl.ONE);
      gl.useProgram(this.ribbonProg);
      gl.uniformMatrix4fv(this.ribbonLoc.uVP, false, vpMatrix);
      gl.uniform2f(this.ribbonLoc.uResolution, this.width, this.height);
      gl.uniform1f(this.ribbonLoc.uTrailLength, this.trailLength);
      gl.uniform4f(this.ribbonLoc.uBoxBounds, halfX, halfY, minZ, maxZ);
      gl.uniform2f(this.ribbonLoc.uTransform, zCenter, scale);
      gl.uniform1i(this.ribbonLoc.uPalette, this.palette);

      // Reduce per-filament opacity slightly when many orbits overlap so additive glow stays refined
      const densityScale = 1.0 / Math.pow(Math.max(1, this.system.activeCount), 0.28);

      // 3a. Orthogonal 2D wall projections (XY floor, XZ back, YZ side)
      if (this.showProjections) {
        gl.uniform1f(this.ribbonLoc.uBaseWidth, 2.4 * this.dpr * this.glowScale);
        gl.uniform1f(this.ribbonLoc.uOpacity, 0.22 * densityScale);
        for (let plane = 1; plane <= 3; plane++) {
          gl.uniform1i(this.ribbonLoc.uPlane, plane);
          for (let i = 0; i < this.system.activeCount; i++) {
            this.drawTrajectoryStrip(this.system.trajectories[i], this.trajGPUs[i]);
          }
        }
      }

      // 3b. Primary 3D luminous phase-space trajectories
      gl.uniform1i(this.ribbonLoc.uPlane, 0);
      gl.uniform1f(this.ribbonLoc.uBaseWidth, 4.6 * this.dpr * this.glowScale);
      gl.uniform1f(this.ribbonLoc.uOpacity, 0.72 * densityScale);
      for (let i = 0; i < this.system.activeCount; i++) {
        this.drawTrajectoryStrip(this.system.trajectories[i], this.trajGPUs[i]);
      }

      // 4. Equilibrium Fixed Points (O, C+, C-)
      gl.useProgram(this.pointProg);
      gl.uniformMatrix4fv(this.pointLoc.uVP, false, vpMatrix);
      gl.uniform2f(this.pointLoc.uTransform, zCenter, scale);
      gl.uniform1f(this.pointLoc.uDpr, this.dpr);

      if (this.showEquilibria) {
        const eqs = this.system.getEquilibria();
        for (let i = 0; i < eqs.length; i++) {
          const e = eqs[i];
          const off = i * 7;
          this.eqData[off] = e.x;
          this.eqData[off + 1] = e.y;
          this.eqData[off + 2] = e.z;
          if (e.kind === "origin") {
            this.eqData[off + 3] = 0.65;
            this.eqData[off + 4] = 0.76;
            this.eqData[off + 5] = 0.95;
            this.eqData[off + 6] = 14.0;
          } else {
            this.eqData[off + 3] = 1.0;
            this.eqData[off + 4] = 0.72;
            this.eqData[off + 5] = 0.34;
            this.eqData[off + 6] = 17.0;
          }
        }
        gl.uniform1i(this.pointLoc.uRingMode, 1);
        gl.bindVertexArray(this.eqVao);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.eqVbo);
        gl.bufferSubData(gl.ARRAY_BUFFER, 0, this.eqData.subarray(0, eqs.length * 7));
        gl.drawArrays(gl.POINTS, 0, eqs.length);
      }

      // 5. Incandescent Leading Particle Heads
      for (let i = 0; i < this.system.activeCount; i++) {
        const t = this.system.trajectories[i];
        const c = this.getHeadColor(i);
        const off = i * 7;
        this.headData[off] = t.x;
        this.headData[off + 1] = t.y;
        this.headData[off + 2] = t.z;
        this.headData[off + 3] = c[0];
        this.headData[off + 4] = c[1];
        this.headData[off + 5] = c[2];
        this.headData[off + 6] = 18.0 * (0.7 + 0.3 * this.glowScale);
      }
      gl.uniform1i(this.pointLoc.uRingMode, 0);
      gl.bindVertexArray(this.headVao);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.headVbo);
      gl.bufferSubData(
        gl.ARRAY_BUFFER,
        0,
        this.headData.subarray(0, this.system.activeCount * 7)
      );
      gl.drawArrays(gl.POINTS, 0, this.system.activeCount);

      gl.bindVertexArray(null);
    }
  }

  // =========================================================================
  // 2D HiDPI Overlay (Crisp 3D Axis Labels, Fixed Point Labels & Sparkline)
  // =========================================================================
  class HudOverlay {
    constructor(hudCanvas, sparkCanvas, system) {
      this.canvas = hudCanvas;
      this.ctx = hudCanvas.getContext("2d");
      this.sparkCanvas = sparkCanvas;
      this.sparkCtx = sparkCanvas.getContext("2d");
      this.system = system;
      this.cssWidth = 1;
      this.cssHeight = 1;
      this.dpr = 1;
    }

    resize(cssWidth, cssHeight) {
      this.dpr = Math.min(window.devicePixelRatio || 1, 2);
      this.cssWidth = cssWidth;
      this.cssHeight = cssHeight;
      this.canvas.width = Math.max(1, Math.floor(cssWidth * this.dpr));
      this.canvas.height = Math.max(1, Math.floor(cssHeight * this.dpr));

      // HiDPI sparkline
      const sw = 260;
      const sh = 44;
      this.sparkCanvas.width = Math.floor(sw * this.dpr);
      this.sparkCanvas.height = Math.floor(sh * this.dpr);
    }

    projectMath(vp, x, y, z) {
      const { zCenter, scale } = this.system.bounds;
      const wx = x * scale;
      const wy = (z - zCenter) * scale;
      const wz = y * scale;
      return Mat4.projectPoint(vp, wx, wy, wz, this.cssWidth, this.cssHeight);
    }

    drawOverlay(vp, showBox, showEquilibria) {
      const ctx = this.ctx;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ctx.clearRect(0, 0, this.cssWidth, this.cssHeight);

      const { halfX, halfY, minZ, maxZ } = this.system.bounds;

      // Axis labels & subtle plane badges
      if (showBox) {
        const axes = [
          { label: "X", x: halfX + 2.5, y: -halfY, z: minZ, color: "rgba(95, 232, 255, 0.85)" },
          { label: "Y", x: -halfX, y: halfY + 2.5, z: minZ, color: "rgba(196, 138, 255, 0.85)" },
          { label: "Z", x: -halfX, y: -halfY, z: maxZ + 2.5, color: "rgba(255, 178, 92, 0.85)" },
        ];
        ctx.font = '500 11px "JetBrains Mono", monospace';
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        for (const a of axes) {
          const p = this.projectMath(vp, a.x, a.y, a.z);
          if (!p) continue;
          ctx.fillStyle = a.color;
          ctx.fillText(a.label, p.x, p.y);
        }

        // Subtle projection plane captions
        const planes = [
          { label: "XY", x: halfX * 0.72, y: halfY * 0.78, z: minZ },
          { label: "XZ", x: halfX * 0.72, y: -halfY, z: maxZ * 0.86 },
          { label: "YZ", x: -halfX, y: halfY * 0.76, z: maxZ * 0.86 },
        ];
        ctx.font = '500 9.5px "JetBrains Mono", monospace';
        ctx.fillStyle = "rgba(148, 179, 255, 0.34)";
        for (const pl of planes) {
          const p = this.projectMath(vp, pl.x, pl.y, pl.z);
          if (!p) continue;
          ctx.fillText(pl.label, p.x, p.y);
        }
      }

      // Equilibrium Fixed Point Labels
      if (showEquilibria) {
        const eqs = this.system.getEquilibria();
        ctx.font = '500 11px "JetBrains Mono", monospace';
        ctx.textAlign = "left";
        ctx.textBaseline = "middle";
        for (const e of eqs) {
          const p = this.projectMath(vp, e.x, e.y, e.z);
          if (!p) continue;
          ctx.fillStyle =
            e.kind === "origin"
              ? "rgba(186, 208, 248, 0.72)"
              : "rgba(255, 206, 138, 0.9)";
          ctx.fillText(e.label, p.x + 9, p.y - 7);
        }
      }
    }

    drawSparkline() {
      const ctx = this.sparkCtx;
      const w = 260;
      const h = 44;
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);

      // Zero midline
      ctx.strokeStyle = "rgba(148, 179, 255, 0.14)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(0, h * 0.5);
      ctx.lineTo(w, h * 0.5);
      ctx.stroke();

      const scaleX = Math.max(18, this.system.bounds.halfX);
      const drawSeries = (arr, color, lineWidth) => {
        if (arr.length < 2) return;
        ctx.strokeStyle = color;
        ctx.lineWidth = lineWidth;
        ctx.beginPath();
        const n = this.system.sparkCapacity;
        const startX = w - ((arr.length - 1) / (n - 1)) * w;
        for (let i = 0; i < arr.length; i++) {
          const px = startX + (i / (n - 1)) * w;
          const py = h * 0.5 - Math.max(-0.92, Math.min(0.92, arr[i] / scaleX)) * (h * 0.46);
          if (i === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        }
        ctx.stroke();
      };

      if (this.system.isDualCompare() && this.system.activeCount >= 2) {
        drawSeries(this.system.sparkX1, "rgba(255, 118, 82, 0.9)", 1.5);
      }
      drawSeries(this.system.sparkX0, "rgba(56, 232, 255, 0.95)", 1.6);
    }
  }

  // =========================================================================
  // Smooth Damped Orbit Camera
  // =========================================================================
  class OrbitCamera {
    constructor() {
      this.theta = -0.62;
      this.phi = 1.18;
      this.radius = 2.95;
      this.target = [0.06, -0.04, 0];

      this.targetTheta = this.theta;
      this.targetPhi = this.phi;
      this.targetRadius = this.radius;
      this.goalTarget = [...this.target];

      this.autoOrbit = true;
      this.isDragging = false;
      this.viewMatrix = Mat4.create();
      this.projMatrix = Mat4.create();
      this.vpMatrix = Mat4.create();
    }

    setPresetView(view) {
      this.goalTarget = [0.06, -0.04, 0];
      if (view === "iso") {
        this.targetTheta = -0.62;
        this.targetPhi = 1.18;
        this.targetRadius = 2.95;
      } else if (view === "xz") {
        // Pure butterfly face-on view (looking along +Y axis)
        this.targetTheta = 0.0;
        this.targetPhi = Math.PI * 0.5;
        this.targetRadius = 3.1;
      } else if (view === "xy") {
        // Top-down view onto XY plane
        this.targetTheta = 0.0;
        this.targetPhi = 0.04;
        this.targetRadius = 3.1;
      } else if (view === "yz") {
        // Side view onto YZ plane
        this.targetTheta = Math.PI * 0.5;
        this.targetPhi = Math.PI * 0.5;
        this.targetRadius = 3.1;
      }
    }

    update(dt, aspect) {
      if (this.autoOrbit && !this.isDragging) {
        this.targetTheta += dt * 0.16;
      }
      const damp = 1.0 - Math.exp(-dt * 9.5);
      this.theta += (this.targetTheta - this.theta) * damp;
      this.phi += (this.targetPhi - this.phi) * damp;
      this.radius += (this.targetRadius - this.radius) * damp;
      for (let i = 0; i < 3; i++) {
        this.target[i] += (this.goalTarget[i] - this.target[i]) * damp;
      }

      const sinPhi = Math.sin(this.phi);
      const eye = [
        this.target[0] + this.radius * sinPhi * Math.sin(this.theta),
        this.target[1] + this.radius * Math.cos(this.phi),
        this.target[2] + this.radius * sinPhi * Math.cos(this.theta),
      ];

      Mat4.perspective(this.projMatrix, (42 * Math.PI) / 180, aspect, 0.05, 50.0);
      Mat4.lookAt(this.viewMatrix, eye, this.target, [0, 1, 0]);
      Mat4.multiply(this.vpMatrix, this.projMatrix, this.viewMatrix);
      return this.vpMatrix;
    }

    pan(dx, dy) {
      const panScale = this.radius * 0.0014;
      const right = [Math.cos(this.theta), 0, -Math.sin(this.theta)];
      const up = [
        -Math.cos(this.phi) * Math.sin(this.theta),
        Math.sin(this.phi),
        -Math.cos(this.phi) * Math.cos(this.theta),
      ];
      for (let i = 0; i < 3; i++) {
        this.goalTarget[i] += (-dx * right[i] + dy * up[i]) * panScale;
      }
    }
  }

  // =========================================================================
  // Application Controller & UI Wiring
  // =========================================================================
  function bootstrap() {
    const viewport = document.getElementById("viewport");
    const glCanvas = document.getElementById("gl-canvas");
    const hudCanvas = document.getElementById("hud-canvas");
    const sparkCanvas = document.getElementById("sparkline-canvas");
    const fallbackEl = document.getElementById("webgl-fallback");

    const system = new LorenzSystem();
    let renderer;
    try {
      renderer = new PhaseSpaceRenderer(glCanvas, system);
    } catch (err) {
      console.error(err);
      fallbackEl.hidden = false;
      return;
    }

    const hud = new HudOverlay(hudCanvas, sparkCanvas, system);
    const camera = new OrbitCamera();

    let isRunning = true;
    let simSpeed = 1.0;
    let stepAccumulator = 0;
    let currentPreset = "classic";
    let uiHidden = false;

    // DOM References
    const statusDot = document.getElementById("status-dot");
    const btnPlay = document.getElementById("btn-play");
    const iconPause = document.getElementById("icon-pause");
    const iconPlay = document.getElementById("icon-play");
    const labelPlay = document.getElementById("label-play");
    const btnReset = document.getElementById("btn-reset");
    const btnPerturb = document.getElementById("btn-perturb");
    const btnDefaults = document.getElementById("btn-defaults");
    const btnTogglePanel = document.getElementById("btn-toggle-panel");
    const controlPanel = document.getElementById("control-panel");

    const sliderSigma = document.getElementById("slider-sigma");
    const sliderRho = document.getElementById("slider-rho");
    const sliderBeta = document.getElementById("slider-beta");
    const sliderDt = document.getElementById("slider-dt");
    const sliderSpeed = document.getElementById("slider-speed");
    const sliderTrail = document.getElementById("slider-trail");
    const sliderWidth = document.getElementById("slider-width");
    const sliderCount = document.getElementById("slider-count");

    const outSigma = document.getElementById("out-sigma");
    const outRho = document.getElementById("out-rho");
    const outBeta = document.getElementById("out-beta");
    const outDt = document.getElementById("out-dt");
    const outSpeed = document.getElementById("out-speed");
    const outTrail = document.getElementById("out-trail");
    const outWidth = document.getElementById("out-width");
    const outCount = document.getElementById("out-count");

    const methodOrderEl = document.getElementById("method-order");
    const methodNoteEl = document.getElementById("method-note");
    const chkCompareRk4 = document.getElementById("chk-compare-rk4");

    const chkProjections = document.getElementById("chk-projections");
    const chkBox = document.getElementById("chk-box");
    const chkEquilibria = document.getElementById("chk-equilibria");
    const chkField = document.getElementById("chk-field");
    const chkOrbit = document.getElementById("chk-orbit");

    const valX = document.getElementById("val-x");
    const valY = document.getElementById("val-y");
    const valZ = document.getElementById("val-z");
    const valSpeed = document.getElementById("val-speed");
    const valTime = document.getElementById("val-time");
    const valDiv = document.getElementById("val-div");
    const metricDiv = document.getElementById("metric-divergence");
    const labelDiv = document.getElementById("label-divergence");
    const sparkLabel = document.getElementById("sparkline-label");

    const presetButtons = Array.from(document.querySelectorAll(".preset-btn"));
    const integratorButtons = Array.from(
      document.querySelectorAll("#integrator-selector .seg-btn")
    );
    const paletteButtons = Array.from(
      document.querySelectorAll("#palette-selector .seg-btn")
    );
    const cameraButtons = Array.from(document.querySelectorAll(".pill-btn"));

    function updateMethodNote() {
      const info = INTEGRATORS[system.method] || INTEGRATORS.rk4;
      methodOrderEl.textContent = info.order;
      if (system.hasBlowup) {
        methodNoteEl.textContent = `Unstable blowup at Δt = ${system.dt.toFixed(4)} — lower Δt or reset`;
        methodNoteEl.classList.add("warning");
      } else {
        methodNoteEl.textContent = info.note;
        methodNoteEl.classList.remove("warning");
      }
    }

    function syncControlsUI() {
      sliderSigma.value = system.sigma;
      outSigma.textContent = system.sigma.toFixed(2);
      sliderRho.value = system.rho;
      outRho.textContent = system.rho.toFixed(2);
      sliderBeta.value = system.beta;
      outBeta.textContent = system.beta.toFixed(2);

      sliderDt.value = system.dt;
      outDt.textContent = system.dt.toFixed(4);
      chkCompareRk4.checked = system.compareIntegrator;

      sliderSpeed.value = simSpeed;
      outSpeed.textContent = `${simSpeed.toFixed(2)}×`;
      sliderTrail.value = renderer.trailLength;
      outTrail.textContent = String(renderer.trailLength);
      sliderWidth.value = renderer.glowScale;
      outWidth.textContent = `${renderer.glowScale.toFixed(2)}×`;
      sliderCount.value = system.activeCount;
      outCount.textContent = String(system.activeCount);

      integratorButtons.forEach((btn) => {
        btn.classList.toggle("active", btn.dataset.method === system.method);
      });

      paletteButtons.forEach((btn) => {
        btn.classList.toggle("active", Number(btn.dataset.palette) === renderer.palette);
      });

      presetButtons.forEach((btn) => {
        btn.classList.toggle("active", btn.dataset.preset === currentPreset);
      });

      updateMethodNote();

      metricDiv.hidden = !system.isDualCompare();
      if (system.compareIntegrator) {
        const info = INTEGRATORS[system.method] || INTEGRATORS.rk4;
        labelDiv.textContent = "log₁₀‖err‖";
        sparkLabel.textContent = `${info.name} (cyan) vs Ref RK4 (coral)`;
      } else if (system.compareMode) {
        labelDiv.textContent = "log₁₀‖Δr‖";
        sparkLabel.textContent = "x₀(t) vs x₁(t) twin divergence";
      } else {
        sparkLabel.textContent = "x(t) phase waveform";
      }
    }

    function setRunning(running) {
      isRunning = running;
      iconPause.hidden = !isRunning;
      iconPlay.hidden = isRunning;
      labelPlay.textContent = isRunning ? "Pause" : "Resume";
      statusDot.classList.toggle("paused", !isRunning);
    }

    function applyPreset(name) {
      const p = PRESETS[name];
      if (!p) return;
      currentPreset = name;
      system.sigma = p.sigma;
      system.rho = p.rho;
      system.beta = p.beta;
      system.activeCount = p.count;
      renderer.trailLength = p.trailLength;
      renderer.palette = p.palette;
      simSpeed = p.speed;

      system.seedTrajectories(p.mode, p.warmup, p.burnIn || 0);
      renderer.rebuildChamberGeometry();
      if (renderer.showField) renderer.rebuildFieldGeometry();
      syncControlsUI();
    }

    // Parameter Sliders
    const onSystemParamChange = () => {
      currentPreset = "";
      system.sigma = parseFloat(sliderSigma.value);
      system.rho = parseFloat(sliderRho.value);
      system.beta = parseFloat(sliderBeta.value);
      system.updateTargetBounds(false);
      if (renderer.showField) renderer.rebuildFieldGeometry();
      syncControlsUI();
    };

    sliderSigma.addEventListener("input", onSystemParamChange);
    sliderRho.addEventListener("input", onSystemParamChange);
    sliderBeta.addEventListener("input", onSystemParamChange);

    integratorButtons.forEach((btn) => {
      btn.addEventListener("click", () => {
        const wasBlowup = system.hasBlowup;
        system.method = btn.dataset.method;
        system.clearMultistepHistory();
        if (system.compareIntegrator) {
          system.activeCount = 2;
          system.seedTrajectories("compare_integrator", 20, 0);
        } else if (wasBlowup) {
          system.seedTrajectories("spread", 250, 200);
        }
        syncControlsUI();
      });
    });

    sliderDt.addEventListener("input", () => {
      system.dt = parseFloat(sliderDt.value);
      outDt.textContent = system.dt.toFixed(4);
      system.clearMultistepHistory();
      if (system.compareIntegrator) {
        system.seedTrajectories("compare_integrator", 20, 0);
      }
      updateMethodNote();
    });

    chkCompareRk4.addEventListener("change", () => {
      if (chkCompareRk4.checked) {
        currentPreset = "";
        system.activeCount = 2;
        renderer.palette = 2; // Distinct cyan vs coral ribbons
        system.seedTrajectories("compare_integrator", 20, 0);
        setRunning(true);
      } else {
        system.compareIntegrator = false;
      }
      syncControlsUI();
    });

    sliderSpeed.addEventListener("input", () => {
      simSpeed = parseFloat(sliderSpeed.value);
      outSpeed.textContent = `${simSpeed.toFixed(2)}×`;
    });

    sliderTrail.addEventListener("input", () => {
      renderer.trailLength = parseInt(sliderTrail.value, 10);
      outTrail.textContent = String(renderer.trailLength);
    });

    sliderWidth.addEventListener("input", () => {
      renderer.glowScale = parseFloat(sliderWidth.value);
      outWidth.textContent = `${renderer.glowScale.toFixed(2)}×`;
    });

    sliderCount.addEventListener("input", () => {
      const nextCount = parseInt(sliderCount.value, 10);
      if (nextCount > system.activeCount) {
        // Initialize newly activated trajectories cleanly near primary attractor
        for (let i = system.activeCount; i < nextCount; i++) {
          const t = system.trajectories[i];
          if (t.count <= 2) {
            const p0 = system.trajectories[0];
            const angle = i * 2.1;
            t.count = 0;
            t.diverged = false;
            t.abHistory.length = 0;
            t.pending.length = 0;
            t.x = p0.x + Math.cos(angle) * 2.5;
            t.y = p0.y + Math.sin(angle) * 2.5;
            t.z = p0.z + ((i % 3) - 1) * 2.0;
            system.rk4Step(t, 1e-7);
            t.abHistory.length = 0;
          }
        }
      }
      system.activeCount = nextCount;
      if (nextCount < 2) {
        system.compareMode = false;
        system.compareIntegrator = false;
      }
      syncControlsUI();
    });

    // Buttons
    btnPlay.addEventListener("click", () => setRunning(!isRunning));

    btnReset.addEventListener("click", () => {
      if (system.compareIntegrator) {
        system.activeCount = 2;
        system.seedTrajectories("compare_integrator", 20, 0);
      } else {
        const p = PRESETS[currentPreset];
        if (p) {
          system.seedTrajectories(
            p.mode,
            p.mode === "butterfly" ? 40 : 400,
            p.burnIn || 0
          );
        } else {
          system.seedTrajectories(system.compareMode ? "butterfly" : "spread", 250, 200);
        }
      }
      renderer.rebuildChamberGeometry();
      syncControlsUI();
    });

    btnPerturb.addEventListener("click", () => {
      currentPreset = "butterfly";
      renderer.palette = 2;
      system.splitFromPrimary();
      setRunning(true);
      syncControlsUI();
    });

    btnDefaults.addEventListener("click", () => {
      system.method = "rk4";
      system.dt = DEFAULT_DT;
      applyPreset("classic");
    });

    presetButtons.forEach((btn) => {
      btn.addEventListener("click", () => applyPreset(btn.dataset.preset));
    });

    paletteButtons.forEach((btn) => {
      btn.addEventListener("click", () => {
        renderer.palette = Number(btn.dataset.palette);
        syncControlsUI();
      });
    });

    cameraButtons.forEach((btn) => {
      btn.addEventListener("click", () => {
        const view = btn.dataset.view;
        camera.setPresetView(view);
        // Pause auto-orbit when locking onto an orthogonal 2D plane view
        if (view !== "iso") {
          camera.autoOrbit = false;
          chkOrbit.checked = false;
        }
        cameraButtons.forEach((b) => b.classList.toggle("active", b === btn));
      });
    });

    // Toggles
    chkProjections.addEventListener("change", () => {
      renderer.showProjections = chkProjections.checked;
    });
    chkBox.addEventListener("change", () => {
      renderer.showBox = chkBox.checked;
    });
    chkEquilibria.addEventListener("change", () => {
      renderer.showEquilibria = chkEquilibria.checked;
    });
    chkField.addEventListener("change", () => {
      renderer.showField = chkField.checked;
      if (renderer.showField) renderer.rebuildFieldGeometry();
    });
    chkOrbit.addEventListener("change", () => {
      camera.autoOrbit = chkOrbit.checked;
    });

    btnTogglePanel.addEventListener("click", () => {
      const collapsed = controlPanel.classList.toggle("collapsed");
      btnTogglePanel.setAttribute("aria-expanded", String(!collapsed));
    });

    // Pointer Controls (Orbit, Pan, Pinch-Zoom, Wheel-Zoom)
    let activePointers = new Map();
    let lastPinchDist = 0;

    viewport.addEventListener("pointerdown", (e) => {
      if (e.button !== 0 && e.button !== 2) return;
      viewport.setPointerCapture(e.pointerId);
      activePointers.set(e.pointerId, { x: e.clientX, y: e.clientY, btn: e.button });
      camera.isDragging = true;
      viewport.classList.add("dragging");
      // Clear active orthographic pill highlight when user manually orbits
      cameraButtons.forEach((b) => b.classList.toggle("active", b.dataset.view === "iso"));
    });

    viewport.addEventListener("pointermove", (e) => {
      const prev = activePointers.get(e.pointerId);
      if (!prev) return;

      if (activePointers.size === 1) {
        const dx = e.clientX - prev.x;
        const dy = e.clientY - prev.y;
        if (e.shiftKey || prev.btn === 2) {
          camera.pan(dx, dy);
        } else {
          camera.targetTheta -= dx * 0.0065;
          camera.targetPhi = Math.max(
            0.04,
            Math.min(Math.PI - 0.04, camera.targetPhi - dy * 0.0065)
          );
        }
        prev.x = e.clientX;
        prev.y = e.clientY;
      } else if (activePointers.size === 2) {
        prev.x = e.clientX;
        prev.y = e.clientY;
        const pts = Array.from(activePointers.values());
        const dist = Math.hypot(pts[0].x - pts[1].x, pts[0].y - pts[1].y);
        if (lastPinchDist > 0) {
          const factor = lastPinchDist / Math.max(1, dist);
          camera.targetRadius = Math.max(1.05, Math.min(8.0, camera.targetRadius * factor));
        }
        lastPinchDist = dist;
      }
    });

    const endPointer = (e) => {
      activePointers.delete(e.pointerId);
      if (activePointers.size < 2) lastPinchDist = 0;
      if (activePointers.size === 0) {
        camera.isDragging = false;
        viewport.classList.remove("dragging");
      }
    };
    viewport.addEventListener("pointerup", endPointer);
    viewport.addEventListener("pointercancel", endPointer);
    viewport.addEventListener("contextmenu", (e) => e.preventDefault());

    viewport.addEventListener(
      "wheel",
      (e) => {
        e.preventDefault();
        const factor = Math.exp(e.deltaY * 0.0011);
        camera.targetRadius = Math.max(1.05, Math.min(8.0, camera.targetRadius * factor));
      },
      { passive: false }
    );

    // Keyboard Shortcuts
    window.addEventListener("keydown", (e) => {
      if (e.target.tagName === "INPUT" || e.target.tagName === "TEXTAREA") return;
      if (e.code === "Space") {
        e.preventDefault();
        setRunning(!isRunning);
      } else if (e.key === "r" || e.key === "R") {
        btnReset.click();
      } else if (e.key === "h" || e.key === "H") {
        uiHidden = !uiHidden;
        document.body.classList.toggle("ui-hidden", uiHidden);
        controlPanel.classList.toggle("collapsed", uiHidden);
        btnTogglePanel.setAttribute("aria-expanded", String(!uiHidden));
      } else if (e.key === "1") {
        cameraButtons[0].click();
      } else if (e.key === "2") {
        cameraButtons[1].click();
      } else if (e.key === "3") {
        cameraButtons[2].click();
      } else if (e.key === "4") {
        cameraButtons[3].click();
      }
    });

    // Resize Handling
    function handleResize() {
      const w = viewport.clientWidth || window.innerWidth;
      const h = viewport.clientHeight || window.innerHeight;
      renderer.resize(w, h);
      hud.resize(w, h);
    }
    window.addEventListener("resize", handleResize);
    handleResize();

    // Start with Classic Chaos preset
    applyPreset("classic");

    // Main Animation Loop
    let lastTime = performance.now();
    let hudUpdateCounter = 0;

    function frame(now) {
      const dtSec = Math.min(0.05, Math.max(0.001, (now - lastTime) / 1000));
      lastTime = now;

      // Smoothly adapt bounding chamber when parameters change
      if (system.lerpBounds(1.0 - Math.exp(-dtSec * 6.0))) {
        renderer.rebuildChamberGeometry();
        if (renderer.showField) renderer.rebuildFieldGeometry();
      }

      // Advance selected ODE integrator at consistent physical time rate
      if (isRunning) {
        const simTimePerSec = 1.76 * simSpeed;
        const stepsPerSec = simTimePerSec / system.dt;
        stepAccumulator += dtSec * stepsPerSec;
        const steps = Math.min(96, Math.floor(stepAccumulator));
        if (steps > 0) {
          stepAccumulator -= steps;
          const prevBlowup = system.hasBlowup;
          system.advance(steps, system.dt);
          if (system.hasBlowup !== prevBlowup) {
            updateMethodNote();
          }
        }
      }

      // Render WebGL2 scene & HiDPI HUD overlay
      const aspect = Math.max(0.1, glCanvas.clientWidth / Math.max(1, glCanvas.clientHeight));
      const vp = camera.update(dtSec, aspect);
      renderer.render(vp);
      hud.drawOverlay(vp, renderer.showBox, renderer.showEquilibria);

      // Update numeric telemetry & sparkline at ~20Hz for effortless readability
      hudUpdateCounter++;
      if (hudUpdateCounter >= 3) {
        hudUpdateCounter = 0;
        const p0 = system.trajectories[0];
        valX.textContent = p0.diverged ? "∞" : p0.x.toFixed(2);
        valY.textContent = p0.diverged ? "∞" : p0.y.toFixed(2);
        valZ.textContent = p0.diverged ? "∞" : p0.z.toFixed(2);
        valSpeed.textContent = p0.diverged ? "∞" : p0.speed.toFixed(1);
        valTime.textContent = system.time.toFixed(2);

        if (system.isDualCompare()) {
          const logDiv = system.getDivergenceLog10();
          if (logDiv !== null) {
            valDiv.textContent = Number.isFinite(logDiv) ? logDiv.toFixed(2) : "∞";
          }
        }
        hud.drawSparkline();
      }

      requestAnimationFrame(frame);
    }

    requestAnimationFrame(frame);
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", bootstrap);
  } else {
    bootstrap();
  }
})();
