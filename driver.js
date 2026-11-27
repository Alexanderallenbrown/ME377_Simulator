// ============================================================================
// driver.js - Station-Based Pure Pursuit (P/PD) + Speed Profile Controller
// ============================================================================

class DriverController {
  /**
   * @param {string} roadText  - Text with columns: station, X, Y, Z
   * @param {string} speedText - Text with columns: station, goal_speed, goal_lateral_offset
   * @param {object} config    - Controller gains and vehicle wheelbase/steer ratio
   */
  constructor(roadText, speedText, config = {}) {
    this.road = this.parseColumns(roadText, ['s', 'X', 'Y', 'Z']);
    this.profile = this.parseColumns(speedText, ['s', 'v_goal', 'offset']);

    this.cfg = {
      wheelbase: 2.70,          // L = a + b [m]
      steerRatio: 15.0,         // Nominal handwheel-to-roadwheel ratio
      lookaheadMin: 6.0,        // Minimum lookahead distance [m]
      lookaheadGain: 0.45,      // Lookahead time headway [s] (Ld = min + gain * vx)
      speedPreviewDist: 10.0,   // Look ahead on speed profile for braking [m]
      kpSteer: 1.0,             // Pure pursuit proportional gain (1.0 = exact geometric PP)
      kdSteer: 0.0,             // Derivative damping on lateral error rate (set >0 for PD)
      kpSpeed: 18.0,            // Longitudinal P gain [% / (m/s)]
      kiSpeed: 3.0,             // Longitudinal I gain [% / m]
      maxHandwheelRad: 9.42,    // 540 deg limit
      ...config
    };

    this.speedIntegral = 0;
    this.prevLatError = 0;
  }

  parseColumns(text, keys) {
    return text
      .trim()
      .split('\n')
      .map(line => line.split('#')[0].trim())
      .filter(line => line.length > 0)
      .map(line => {
        const vals = line.split(/[\s,]+/).map(Number);
        const obj = {};
        keys.forEach((k, idx) => (obj[k] = vals[idx] ?? 0));
        return obj;
      })
      .sort((a, b) => a.s - b.s);
  }

  // Interpolate road point (X, Y, Z, heading psi_road) at any station s
  sampleRoadAtStation(s) {
    const r = this.road;
    if (s <= r[0].s) {
      const psi = Math.atan2(r[1].Y - r[0].Y, r[1].X - r[0].X);
      return { X: r[0].X, Y: r[0].Y, Z: r[0].Z, psi };
    }
    const last = r.length - 1;
    if (s >= r[last].s) {
      const psi = Math.atan2(r[last].Y - r[last - 1].Y, r[last].X - r[last - 1].X);
      return { X: r[last].X, Y: r[last].Y, Z: r[last].Z, psi };
    }

    for (let i = 0; i < last; i++) {
      if (s >= r[i].s && s <= r[i + 1].s) {
        const t = (s - r[i].s) / (r[i + 1].s - r[i].s);
        const X = r[i].X + t * (r[i + 1].X - r[i].X);
        const Y = r[i].Y + t * (r[i + 1].Y - r[i].Y);
        const Z = r[i].Z + t * (r[i + 1].Z - r[i].Z);
        const psi = Math.atan2(r[i + 1].Y - r[i].Y, r[i + 1].X - r[i].X);
        return { X, Y, Z, psi };
      }
    }
    return { ...r[last], psi: 0 };
  }

  sampleProfileAtStation(s) {
    const p = this.profile;
    if (s <= p[0].s) return { v_goal: p[0].v_goal, offset: p[0].offset };
    const last = p.length - 1;
    if (s >= p[last].s) return { v_goal: p[last].v_goal, offset: p[last].offset };

    for (let i = 0; i < last; i++) {
      if (s >= p[i].s && s <= p[i + 1].s) {
        const t = (s - p[i].s) / (p[i + 1].s - p[i].s);
        return {
          v_goal: p[i].v_goal + t * (p[i + 1].v_goal - p[i].v_goal),
          offset: p[i].offset + t * (p[i + 1].offset - p[i].offset)
        };
      }
    }
    return { v_goal: p[last].v_goal, offset: p[last].offset };
  }

  // Project vehicle (X, Y) onto road polyline to find current station & cross-track error
  findCurrentStation(X, Y) {
    let bestDistSq = Infinity;
    let bestStation = this.road[0].s;
    let bestLatError = 0;

    for (let i = 0; i < this.road.length - 1; i++) {
      const p0 = this.road[i];
      const p1 = this.road[i + 1];
      const dx = p1.X - p0.X;
      const dy = p1.Y - p0.Y;
      const segLenSq = dx * dx + dy * dy;
      if (segLenSq < 1e-9) continue;

      const t = Math.max(0, Math.min(1, ((X - p0.X) * dx + (Y - p0.Y) * dy) / segLenSq));
      const projX = p0.X + t * dx;
      const projY = p0.Y + t * dy;

      const errX = X - projX;
      const errY = Y - projY;
      const distSq = errX * errX + errY * errY;

      if (distSq < bestDistSq) {
        bestDistSq = distSq;
        bestStation = p0.s + t * (p1.s - p0.s);
        // Signed lateral error in ISO (+ = vehicle is left of centerline)
        const segLen = Math.sqrt(segLenSq);
        bestLatError = (-dy * errX + dx * errY) / segLen;
      }
    }
    return { station: bestStation, latError: bestLatError };
  }

  update(state, dt) {
    const [X, Y, psi, vx, vy] = state;
    const { station, latError } = this.findCurrentStation(X, Y);

    // --- 1. Lateral Control: Pure Pursuit + P/PD ---
    const Ld = this.cfg.lookaheadMin + this.cfg.lookaheadGain * Math.max(0, vx);
    const targetStation = station + Ld;
    const roadPt = this.sampleRoadAtStation(targetStation);
    const profTarget = this.sampleProfileAtStation(targetStation);

    // Apply goal_lateral_offset along ISO left normal (-sin(psi), +cos(psi))
    const targetX = roadPt.X - profTarget.offset * Math.sin(roadPt.psi);
    const targetY = roadPt.Y + profTarget.offset * Math.cos(roadPt.psi);

    // Transform target point into vehicle body frame (ISO: +x fwd, +y left)
    const dX = targetX - X;
    const dY = targetY - Y;
    const cosPsi = Math.cos(psi), sinPsi = Math.sin(psi);
    const xVeh =  dX * cosPsi + dY * sinPsi;
    const yVeh = -dX * sinPsi + dY * cosPsi;
    const actualLdSq = Math.max(1.0, xVeh * xVeh + yVeh * yVeh);

    // Pure pursuit roadwheel angle + optional PD damping on tracking error
    const profNow = this.sampleProfileAtStation(station);
    const trackingErr = latError - profNow.offset;
    const dTrackingErr = dt > 0 ? (trackingErr - this.prevLatError) / dt : 0;
    this.prevLatError = trackingErr;

    const deltaPP = Math.atan((2 * this.cfg.wheelbase * yVeh) / actualLdSq);
    const roadwheelCmd = this.cfg.kpSteer * deltaPP - this.cfg.kdSteer * dTrackingErr;
    const handwheelRad = Math.max(
      -this.cfg.maxHandwheelRad,
      Math.min(this.cfg.maxHandwheelRad, roadwheelCmd * this.cfg.steerRatio)
    );

    // --- 2. Longitudinal Control: Speed PI -> Throttle [0..100] & Brake [0..100] ---
    const profSpeed = this.sampleProfileAtStation(station + this.cfg.speedPreviewDist);
    const speedErr = profSpeed.v_goal - vx;

    this.speedIntegral = Math.max(-15, Math.min(15, this.speedIntegral + speedErr * dt));
    const accelCmd = this.cfg.kpSpeed * speedErr + this.cfg.kiSpeed * this.speedIntegral;

    let throttlePct = 0;
    let brakePct = 0;
    if (accelCmd >= 0) {
      throttlePct = Math.min(100, accelCmd);
    } else {
      brakePct = Math.min(100, -accelCmd);
    }

    return {
      handwheelRad,
      throttlePct,
      brakePct,
      debug: { station, latError, v_goal: profSpeed.v_goal, targetX, targetY }
    };
  }
}
