// sim_iso.js - Headless 10-DOF Vehicle + Brush Tire + Dynamic Roll Center (ISO 8855: x fwd, y left, z up)


// Example student text block for RC tables (jounce [m] positive = compression, rc_height [m] above ground)
const rcConfigText = `
[RC_HEIGHT_FRONT]
-0.10, 0.045
-0.05, 0.085
 0.00, 0.120
 0.05, 0.145
 0.10, 0.160

[RC_HEIGHT_REAR]
-0.10, 0.090
-0.05, 0.115
 0.00, 0.140
 0.05, 0.165
 0.10, 0.190
`;

const params = {
  m: 1500,        // Total mass [kg]
  ms: 1320,       // Sprung mass [kg]
  Ixx: 550,       // Roll inertia [kg*m^2]
  Iyy: 2400,      // Pitch inertia [kg*m^2]
  Izz: 2600,      // Yaw inertia [kg*m^2]
  Iw: 1.2,        // Wheel spin inertia [kg*m^2]
  a: 1.15,        // CG to front axle [m]
  b: 1.55,        // CG to rear axle [m]
  tf: 1.56,       // Front track width [m]
  tr: 1.56,       // Rear track width [m]
  h_cg: 0.52,     // CG height above ground [m]
  Re: 0.31,       // Effective tire radius [m]
  g: 9.81,

  // Suspension (per corner)
  ks_f: 28000, cs_f: 2400, Karb_f: 18000,
  ks_r: 24000, cs_r: 2200, Karb_r: 8000,

  // Dynamic Roll Center lookup tables
  rcTableF: parseTable(rcConfigText, 'RC_HEIGHT_FRONT'),
  rcTableR: parseTable(rcConfigText, 'RC_HEIGHT_REAR'),

  // Brush Tire Parameters
  Cx: 95000,      // Longitudinal slip stiffness [N/unit slip]
  Cy: 68000,      // Cornering stiffness [N/rad]
  mu0: 1.02,      // Nominal friction at Fz0
  Fz0: 3678,      // Nominal static load [N]
  k_mu: 3.5e-5,   // Load sensitivity [1/N]
  V_low: 2.0      // Low-speed regularization threshold [m/s]

  // Aerodynamics (ISO: positive Cl = lift, negative Cl = downforce)
  rho: 1.225,     // Air density [kg/m^3]
  Cd: 0.30,       // Drag coefficient [-]
  Cl_f: -0.05,    // Front axle lift coefficient [-] (negative = downforce)
  Cl_r: -0.10,    // Rear axle lift coefficient [-] (negative = downforce)
  Af: 2.20,       // Frontal area [m^2]
  h_aero: 0.55,   // Center of pressure height above ground [m]

  // Steering tables (load steering_parallel.txt into both)
  steerTableFL: parseTable(parallelSteerText),
  steerTableFR: parseTable(parallelSteerText),

  // Brake parameters
  maxBrakeForce: 18000,   // Total vehicle braking force at 100% pedal [N] (~1.2g max decel)
  brakeBiasFront: 0.65,   // Front axle brake force fraction [-]

  // Powertrain parameters (6-speed auto + Gillespie quadratic engine)
  driveType: 'RWD',       // 'FWD' | 'RWD' | 'AWD'
  awdFrontBias: 0.40,     // Front torque fraction when driveType === 'AWD'
  maxTorque: 320,         // Engine peak torque [N*m]
  peakTorqueRPM: 4200,    // RPM at peak torque [rpm]
  torqueCurveShape: 0.55, // Gillespie quadratic roll-off factor [-]
  idleRPM: 850,
  redlineRPM: 6800,
  gearRatios: [3.82, 2.20, 1.52, 1.15, 0.92, 0.78], // 6-speed automatic
  finalDrive: 3.42,
  drivetrainEff: 0.90,
  upshiftRPMMin: 2400,    // Upshift RPM at 0% throttle
  upshiftRPMMax: 6200,    // Upshift RPM at 100% throttle
  downshiftRPMMin: 1200,  // Downshift RPM at 0% throttle
  downshiftRPMMax: 3200,  // Downshift RPM at 100% throttle
};

// ============================================================================
// vehicleclass.js - 10-DOF ISO 8855 Vehicle + Steering, Brakes & Powertrain
// ============================================================================

function parseTable(text, sectionName = null) {
  let block = text;
  if (sectionName) {
    const regex = new RegExp(`\\[${sectionName}\\]([\\s\\S]*?)(?=\\[|$)`);
    const match = text.match(regex);
    if (!match) return [[0, 0]];
    block = match[1];
  }
  return block
    .trim()
    .split('\n')
    .map(line => line.split('#')[0].trim())
    .filter(line => line.length > 0)
    .map(line => line.split(/[\s,]+/).map(Number))
    .sort((a, b) => a[0] - b[0]);
}

function interp1D(table, x) {
  if (x <= table[0][0]) return table[0][1];
  const last = table.length - 1;
  if (x >= table[last][0]) return table[last][1];

  for (let i = 0; i < last; i++) {
    const [x0, y0] = table[i];
    const [x1, y1] = table[i + 1];
    if (x >= x0 && x <= x1) {
      return y0 + ((x - x0) / (x1 - x0)) * (y1 - y0);
    }
  }
  return table[last][1];
}

class Vehicle10DOF_ISO {
  constructor(p) {
    this.p = p;
    this.L = p.a + p.b;

    // Support either single Re or per-corner [Re_FL, Re_FR, Re_RL, Re_RR]
    this.Re = Array.isArray(p.Re) ? p.Re : [p.Re, p.Re, p.Re, p.Re];

    const Fzf = (p.m * p.g * p.b) / (2 * this.L);
    const Fzr = (p.m * p.g * p.a) / (2 * this.L);
    this.Fz_static = [Fzf, Fzf, Fzr, Fzr];

    // ISO 8855: +x forward, +y left, +z up
    this.corners = [
      { x:  p.a, y:  p.tf / 2, ks: p.ks_f, cs: p.cs_f, isFront: true,  Re: this.Re[0] }, // FL
      { x:  p.a, y: -p.tf / 2, ks: p.ks_f, cs: p.cs_f, isFront: true,  Re: this.Re[1] }, // FR
      { x: -p.b, y:  p.tr / 2, ks: p.ks_r, cs: p.cs_r, isFront: false, Re: this.Re[2] }, // RL
      { x: -p.b, y: -p.tr / 2, ks: p.ks_r, cs: p.cs_r, isFront: false, Re: this.Re[3] }  // RR
    ];

    // Transmission state (1-indexed gear: 1 to 6)
    this.currentGear = 1;
    this.engineRPM = p.idleRPM || 850;
  }

  // 1. Steering Subsystem: Handwheel [rad] -> [delta_FL, delta_FR] [rad]
  computeSteering(handwheelRad) {
    const deltaFL = interp1D(this.p.steerTableFL, handwheelRad);
    const deltaFR = interp1D(this.p.steerTableFR, handwheelRad);
    return [deltaFL, deltaFR, 0, 0];
  }

  // 2. Brake Subsystem: brakePct [0..100] -> [T_brake_FL..RR] [N*m]
  computeBrakes(brakePct) {
    const u = Math.max(0, Math.min(100, brakePct)) / 100.0;
    const F_total = u * this.p.maxBrakeForce; // Total braking force [N]
    const biasF = this.p.brakeBiasFront;      // e.g., 0.65 (65% front)

    const F_fl = 0.5 * F_total * biasF;
    const F_fr = 0.5 * F_total * biasF;
    const F_rl = 0.5 * F_total * (1 - biasF);
    const F_rr = 0.5 * F_total * (1 - biasF);

    return [
      F_fl * this.Re[0],
      F_fr * this.Re[1],
      F_rl * this.Re[2],
      F_rr * this.Re[3]
    ];
  }

  // 3. Powertrain Subsystem: 6-Speed Auto + Gillespie Quadratic Engine + Open Diffs
  updateGearbox(vx, throttlePct) {
    const p = this.p;
    const gears = p.gearRatios; // e.g., [3.8, 2.2, 1.5, 1.15, 0.92, 0.78]
    const tFrac = Math.max(0, Math.min(100, throttlePct)) / 100.0;

    // Shift schedule scales linearly with throttle between gentle and WOT shift RPMs
    const upshiftRPM   = p.upshiftRPMMin   + tFrac * (p.upshiftRPMMax   - p.upshiftRPMMin);
    const downshiftRPM = p.downshiftRPMMin + tFrac * (p.downshiftRPMMax - p.downshiftRPMMin);

    if (this.currentGear < gears.length && this.engineRPM > upshiftRPM) {
      this.currentGear++;
    } else if (this.currentGear > 1 && this.engineRPM < downshiftRPM) {
      this.currentGear--;
    }
  }

  computePowertrain(throttlePct, omegas) {
    const p = this.p;
    const u = Math.max(0, Math.min(100, throttlePct)) / 100.0;
    const gearRatio = p.gearRatios[this.currentGear - 1];
    const totalRatio = gearRatio * p.finalDrive;

    // Driven axle speed via open differential averaging
    const wFront = 0.5 * (omegas[0] + omegas[1]);
    const wRear  = 0.5 * (omegas[2] + omegas[3]);

    let wDriveshaft = 0;
    let frontSplit = 0;
    if (p.driveType === 'FWD') {
      wDriveshaft = wFront;
      frontSplit = 1.0;
    } else if (p.driveType === 'RWD') {
      wDriveshaft = wRear;
      frontSplit = 0.0;
    } else { // 'AWD'
      frontSplit = p.awdFrontBias ?? 0.4;
      wDriveshaft = frontSplit * wFront + (1 - frontSplit) * wRear;
    }

    // Engine RPM (clamped at idle to simulate torque converter stall)
    const rawRPM = (Math.max(0, wDriveshaft) * totalRatio * 60) / (2 * Math.PI);
    const rpm = Math.max(p.idleRPM, Math.min(p.redlineRPM, rawRPM));
    this.engineRPM = rpm;

    // Gillespie quadratic torque curve peaking at (peakTorqueRPM, maxTorque)
    const c_e = p.torqueCurveShape ?? 0.55;
    const normDiff = (rpm - p.peakTorqueRPM) / p.peakTorqueRPM;
    const T_wot = Math.max(0, p.maxTorque * (1 - c_e * normDiff * normDiff));

    // Cut drive torque at redline
    const T_engine = rpm >= p.redlineRPM ? 0 : u * T_wot;
    const T_axle_total = T_engine * totalRatio * (p.drivetrainEff ?? 0.90);

    // Open differential splits each axle's torque 50/50 left/right
    const T_front_wheel = 0.5 * T_axle_total * frontSplit;
    const T_rear_wheel  = 0.5 * T_axle_total * (1 - frontSplit);

    return [T_front_wheel, T_front_wheel, T_rear_wheel, T_rear_wheel];
  }

  brushTire(vx_w, vy_w, omega, Fz, Re) {
    if (Fz <= 1.0) return { Fx: 0, Fy: 0 };
    const p = this.p;
    const V_denom = Math.hypot(vx_w, p.V_low);
    const sx = (Re * omega - vx_w) / V_denom;
    const sy = -vy_w / V_denom;
    const s = Math.hypot(sx, sy);

    if (s < 1e-7) return { Fx: 0, Fy: 0 };

    const mu = Math.max(0.2, p.mu0 - p.k_mu * (Fz - p.Fz0));
    const C = Math.hypot(p.Cx * (sx / s), p.Cy * (sy / s));
    const s_sl = (3 * mu * Fz) / C;

    let F_mag;
    if (s < s_sl) {
      const ratio = (C * s) / (3 * mu * Fz);
      F_mag = 3 * mu * Fz * (ratio - ratio * ratio + (ratio * ratio * ratio) / 3);
    } else {
      F_mag = mu * Fz;
    }

    return { Fx: F_mag * (sx / s), Fy: F_mag * (sy / s) };
  }

  // inputs: { handwheelRad, throttlePct, brakePct }
  derivatives(state, inputs) {
    const p = this.p;
    const [X, Y, psi, vx, vy, r, zs, phi, theta, dzs, p_rate, q_rate, w0, w1, w2, w3] = state;
    const omegas = [w0, w1, w2, w3];

    // Evaluate vehicle subsystems from driver commands
    const deltas  = this.computeSteering(inputs.handwheelRad);
    const T_drive = this.computePowertrain(inputs.throttlePct, omegas);
    const T_brake = this.computeBrakes(inputs.brakePct);

    // Aerodynamics (ISO: +x forward, +y left, +z up)
    const q_dyn = 0.5 * p.rho * p.Af * vx * Math.abs(vx);
    const F_drag = -p.Cd * q_dyn;
    const F_aero_zf = 0.5 * p.rho * p.Af * vx * vx * p.Cl_f;
    const F_aero_zr = 0.5 * p.rho * p.Af * vx * vx * p.Cl_r;

    let sumFx = F_drag, sumFy = 0, sumMz = 0;
    let sumFz_susp = 0, sumMx_susp = 0, sumMy_susp = 0;
    let h_rc_f_sum = 0, h_rc_r_sum = 0;
    const dw = [0, 0, 0, 0];
    const Fz_out = [0, 0, 0, 0];

    for (let i = 0; i < 4; i++) {
      const c = this.corners[i];
      const delta = deltas[i];

      const jounce  = -zs + c.x * theta - c.y * phi;
      const djounce = -dzs + c.x * q_rate - c.y * p_rate;

      const h_rc_i = interp1D(c.isFront ? p.rcTableF : p.rcTableR, jounce);
      if (c.isFront) h_rc_f_sum += 0.5 * h_rc_i;
      else           h_rc_r_sum += 0.5 * h_rc_i;

      const vx_c = vx - r * c.y;
      const vy_c = vy + r * c.x;
      const cosD = Math.cos(delta), sinD = Math.sin(delta);
      const vx_w =  vx_c * cosD + vy_c * sinD;
      const vy_w = -vx_c * sinD + vy_c * cosD;

      const F_aero_corner = 0.5 * (c.isFront ? F_aero_zf : F_aero_zr);
      const Fz_est = Math.max(0, this.Fz_static[i] - F_aero_corner);
      const { Fx: Ftx, Fy: Fty } = this.brushTire(vx_w, vy_w, omegas[i], Fz_est, c.Re);
      const Fy_b = Ftx * sinD + Fty * cosD;

      const F_arb = c.isFront
        ? -(Math.sign(c.y) * p.Karb_f * phi) / p.tf
        : -(Math.sign(c.y) * p.Karb_r * phi) / p.tr;

      const F_jack_i = -Fy_b * (h_rc_i / c.y);
      const F_susp_dyn = c.ks * jounce + c.cs * djounce + F_arb;
      const Fz = Math.max(0, this.Fz_static[i] + F_susp_dyn - F_jack_i - F_aero_corner);
      Fz_out[i] = Fz;

      const { Fx: Ftx_act, Fy: Fty_act } = this.brushTire(vx_w, vy_w, omegas[i], Fz, c.Re);
      const Fx_act = Ftx_act * cosD - Fty_act * sinD;
      const Fy_act = Ftx_act * sinD + Fty_act * cosD;

      sumFx += Fx_act;
      sumFy += Fy_act;
      sumMz += c.x * Fy_act - c.y * Fx_act;

      const F_vert_sprung = F_susp_dyn + F_jack_i + F_aero_corner;
      sumFz_susp += F_vert_sprung;
      sumMx_susp += c.y * F_vert_sprung;
      sumMy_susp -= c.x * F_vert_sprung;

      const lowSpeedDamp = 15.0 * Math.exp(-((vx_w / p.V_low) ** 2));
      const T_net = T_drive[i] - T_brake[i] * Math.tanh(omegas[i] * 5.0) - Ftx_act * c.Re - lowSpeedDamp * omegas[i];
      dw[i] = T_net / p.Iw;
    }

    const ax = sumFx / p.m + r * vy;
    const ay = sumFy / p.m - r * vx;
    const dr = sumMz / p.Izz;

    const h_rc_eff = (p.b / this.L) * h_rc_f_sum + (p.a / this.L) * h_rc_r_sum;
    const h_arm = p.h_cg - h_rc_eff;

    const ddzs = sumFz_susp / p.ms;
    const dp = (sumMx_susp + p.ms * ay * h_arm + p.ms * p.g * h_arm * Math.sin(phi)) / p.Ixx;
    const dq = (sumMy_susp - p.ms * ax * p.h_cg + F_drag * p.h_aero + p.ms * p.g * p.h_cg * Math.sin(theta)) / p.Iyy;

    const dX = vx * Math.cos(psi) - vy * Math.sin(psi);
    const dY = vx * Math.sin(psi) + vy * Math.cos(psi);

    return {
      dState: [dX, dY, r, ax - r * vy, ay + r * vx, dr, dzs, p_rate, q_rate, ddzs, dp, dq, ...dw],
      telemetry: {
        ay, Fz: Fz_out, h_rc_eff, F_drag,
        gear: this.currentGear, rpm: this.engineRPM, deltas
      }
    };
  }

  stepRK4(state, inputs, dt) {
    // Update automatic transmission once per integration step (prevents mid-RK4 gear chatter)
    this.updateGearbox(state[3], inputs.throttlePct);

    const add = (a, b, s) => a.map((v, i) => v + b[i] * s);
    const k1 = this.derivatives(state, inputs);
    const k2 = this.derivatives(add(state, k1.dState, 0.5 * dt), inputs);
    const k3 = this.derivatives(add(state, k2.dState, 0.5 * dt), inputs);
    const k4 = this.derivatives(add(state, k3.dState, dt), inputs);

    const nextState = state.map((v, i) =>
      v + (dt / 6) * (k1.dState[i] + 2 * k2.dState[i] + 2 * k3.dState[i] + k4.dState[i])
    );
    return { state: nextState, telemetry: k1.telemetry };
  }
}

// --- Verification Run: Left Step Steer (+0.04 rad) at 20 m/s ---
const sim = new Vehicle10DOF_ISO(params);
const v0 = 20.0;
const w0 = v0 / params.Re;
let state = [0, 0, 0, v0, 0, 0, 0, 0, 0, 0, 0, 0, w0, w0, w0, w0];
const dt = 0.002;

for (let step = 0; step <= 2000; step++) {
  const t = step * dt;
  const steer = t < 0.5 ? 0 : Math.min(0.04, 0.04 * ((t - 0.5) / 0.2));
  const res = sim.stepRK4(state, { steer, T_drive: [0, 0, 25, 25], T_brake: [0, 0, 0, 0] }, dt);
  state = res.state;

  if (step % 500 === 0) {
    console.log(
      `t=${t.toFixed(1)}s | vx=${state[3].toFixed(2)} m/s | r=${state[5].toFixed(3)} rad/s | ` +
      `ay=${res.telemetry.ay.toFixed(2)} m/s^2 | roll=${(state[7] * 57.3).toFixed(2)} deg | ` +
      `zs=${(state[6] * 1000).toFixed(1)} mm | Fz_FR=${res.telemetry.Fz[1].toFixed(0)}N`
    );
  }
}
