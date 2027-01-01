import { Atmosphere } from './Atmosphere.js';
import { MD500_SPECS, groundEffectFactor } from './HelicopterPhysics.js';

/**
 * Pure, DOM/WebGL-independent helicopter realism aerodynamics layer.
 *
 * Augments HelicopterPhysics with continuous real-world rotorcraft phenomena:
 *   - Rotor flapping / inflow / control lag
 *   - Vortex Ring State (VRS / Settling with Power): lift collapse & turbulent buffeting
 *   - Effective Translational Lift (ETL) shudder & transverse-flow roll/pitch coupling
 *   - Retreating Blade Stall (RBS) near high advance ratio (pitch-up + retreating-side roll)
 *   - Unstabilized hover drift, micro-turbulence & collective-rate cross-coupling (SAS OFF)
 *   - Dynamic Rollover hazard on tilted skid contact & hard-landing evaluation
 *   - Low Rotor RPM aerodynamic blade stall (< 82% NR) & Over-Torque gearbox failure
 *   - Survivable grazing tail-rotor strike (tail-stinger bounce + loss of anti-torque)
 */

const G = Atmosphere.G0;
const RHO0 = Atmosphere.RHO0;

function clamp(v, lo, hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

function smoothstep(edge0, edge1, x) {
  if (edge1 <= edge0) return x >= edge1 ? 1 : 0;
  const t = clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

function quatRotate(q, v) {
  const [qx, qy, qz, qw] = q;
  const [vx, vy, vz] = v;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + qw * tx + (qy * tz - qz * ty),
    vy + qw * ty + (qz * tx - qx * tz),
    vz + qw * tz + (qx * ty - qy * tx),
  ];
}

function quatInvRotate(q, v) {
  return quatRotate([-q[0], -q[1], -q[2], q[3]], v);
}

function lowPass(prev, target, dt, tau) {
  if (tau <= 0 || dt <= 0) return target;
  const alpha = 1 - Math.exp(-dt / tau);
  return prev + (target - prev) * alpha;
}

export function createHelicopterRealismState(initialCollective = 0.1) {
  return {
    simTime: 0,
    filteredCollective: clamp(initialCollective, 0, 1),
    filteredElevator: 0,
    filteredAileron: 0,
    filteredRudder: 0,
    collectiveRate: 0,
    prevOnGround: true,
    prevVsi: 0,
    overTorqueStress: 0,
    overTorqueWarned: false,
    overTorqueFailed: false,
    tailRotorFailed: false,
  };
}

export function filterHelicopterInputs(state, rawInputs, dt, realistic = true) {
  const tauCol = realistic ? 0.105 : 0.045;
  const tauCyc = realistic ? 0.085 : 0.035;
  const tauPed = realistic ? 0.045 : 0.025;

  const prevCol = state.filteredCollective;
  const col = lowPass(prevCol, clamp(rawInputs.collective ?? 0, 0, 1), dt, tauCol);
  const elev = lowPass(state.filteredElevator, clamp(rawInputs.elevator ?? 0, -1, 1), dt, tauCyc);
  const ail = lowPass(state.filteredAileron, clamp(rawInputs.aileron ?? 0, -1, 1), dt, tauCyc);
  const targetRud = state.tailRotorFailed ? 0 : clamp(rawInputs.rudder ?? 0, -1, 1);
  const rud = lowPass(state.filteredRudder, targetRud, dt, tauPed);

  state.filteredCollective = col;
  state.filteredElevator = elev;
  state.filteredAileron = ail;
  state.filteredRudder = rud;
  state.collectiveRate = dt > 1e-4 ? clamp((col - prevCol) / dt, -2.5, 2.5) : 0;

  return { collective: col, elevator: elev, aileron: ail, rudder: rud };
}

export function computeVrsIntensity(vDesc, vHover, vTangential, agl, collective) {
  const ratio = vDesc / Math.max(1.5, vHover);
  const onset = smoothstep(0.28, 0.56, ratio);
  const bell = Math.exp(-Math.pow((ratio - 0.82) / 0.38, 2));
  const airspeedRelief = 1 - smoothstep(4.0, 14.5, vTangential);
  const aglFactor = smoothstep(2.5, 8.0, agl);
  const powerFactor = smoothstep(0.14, 0.44, collective);
  return clamp(onset * bell * airspeedRelief * aglFactor * powerFactor, 0, 1);
}

export function computeRetreatingBladeStall(vForward, tipSpeed, loadFactor, airborne) {
  if (!airborne || vForward <= 20) return 0;
  const mu = vForward / Math.max(10, tipSpeed);
  const effectiveMu = mu * (1 + 0.30 * Math.max(0, loadFactor - 1));
  return smoothstep(0.285, 0.385, effectiveMu);
}

export function evaluateHelicopterHardLanding(state, core, telemetry, onWater = false) {
  const wasAirborne = !state.prevOnGround;
  const nowOnGround = Boolean(core.onGround || onWater);
  const impactSink = Math.max(0, -state.prevVsi);
  state.prevOnGround = nowOnGround;
  state.prevVsi = telemetry.vsi ?? core.velocity?.[1] ?? 0;

  if (onWater || !wasAirborne || !nowOnGround || impactSink < 3.6) return null;
  if (impactSink >= 5.8) {
    return { severity: 'crash', sinkRate: impactSink };
  }
  return { severity: 'hard', sinkRate: impactSink };
}

/**
 * Evaluates a grazing tail-rotor surface strike: low sink rate (< 5.5 m/s) and upright
 * attitude (< 45 deg) cause tail-stinger surface bounce and loss of tail-rotor anti-torque
 * rather than an instant catastrophic explosion.
 */
export function applyGrazingTailRotorStrike(core, realismState, strike, telemetry, isWater = false) {
  if (!strike || strike.reason !== 'tail-rotor-strike') return null;
  const sinkRate = Math.max(0, -(telemetry.vsi ?? telemetry.velocity?.[1] ?? 0));
  if (sinkRate >= 5.5 || (strike.tiltDeg || 0) >= 45) return null;

  if (Array.isArray(core.angularVelocity)) {
    core.angularVelocity[0] = Math.max(-2.2, Math.min(core.angularVelocity[0], -0.25) - 0.35);
    telemetry.angularVelocity = [...core.angularVelocity];
  }
  if (Array.isArray(core.position)) {
    core.position[1] += 0.06;
    telemetry.position = [...core.position];
  }
  const firstFailure = Boolean(realismState ? !realismState.tailRotorFailed : !core.tailRotorFailed);
  if (realismState) realismState.tailRotorFailed = true;
  core.tailRotorFailed = true;
  core.yawAssist = false;
  return { reason: 'tail-rotor-strike', isWater: Boolean(isWater), firstFailure, sinkRate, point: strike.point };
}

/**
 * Classifies a helicopter impact into a 3-stage physical severity ladder so
 * low/moderate tail strikes, hard landings, and low-speed rollovers do not
 * jump directly from intact flight into an instant cinematic explosion:
 *   - stage 1 ('partial-damage'): survivable grazing tail strike / moderate hard landing
 *   - stage 2 ('non-explosive-crash'): structural crash, rotor stop, skid slide, dust/smoke only
 *   - stage 3 ('explosive-crash'): high-energy impact, extreme sink rate, or building strike
 */
export function classifyHelicopterImpactStage({
  reason = 'rotor-strike',
  sinkRateMps = 0,
  speedMps = 0,
  tiltDeg = 0,
} = {}) {
  const sink = Math.max(0, Number.isFinite(sinkRateMps) ? sinkRateMps : 0);
  const speed = Math.max(0, Number.isFinite(speedMps) ? speedMps : 0);
  const tilt = Math.max(0, Number.isFinite(tiltDeg) ? tiltDeg : 0);

  if (reason === 'building') {
    return { stage: 3, severity: 'explosive-crash', allowIgnition: true, breakupScale: 1.0, cameraTrauma: 1.0 };
  }

  if (reason === 'tail-rotor-strike' && sink < 5.5 && tilt < 45) {
    return { stage: 1, severity: 'partial-damage', allowIgnition: false, breakupScale: 0, cameraTrauma: 0.3 };
  }
  if (reason === 'hard-landing' && sink >= 3.6 && sink < 5.8) {
    return { stage: 1, severity: 'partial-damage', allowIgnition: false, breakupScale: 0, cameraTrauma: 0.35 };
  }

  const highEnergySpeed = speed >= 28.0; // ~101 km/h (~54 kt)
  const extremeTailSink = reason === 'tail-rotor-strike' && sink >= 8.5;
  const extremeVerticalSink = sink >= 10.0;
  if (highEnergySpeed || extremeTailSink || extremeVerticalSink) {
    return { stage: 3, severity: 'explosive-crash', allowIgnition: true, breakupScale: 1.0, cameraTrauma: 1.0 };
  }

  return { stage: 2, severity: 'non-explosive-crash', allowIgnition: false, breakupScale: 0.35, cameraTrauma: 0.5 };
}

function computeAerodynamicTerms(core, filtered, specs, realismScale) {
  const q = core.quaternion || [0, 0, 0, 1];
  const vBody = quatInvRotate(q, core.velocity || [0, 0, 0]);
  const vForward = -vBody[2];
  const vRight = vBody[0];
  const vUp = vBody[1];
  const vTangential = Math.hypot(vForward, vRight);

  const s = specs || MD500_SPECS;
  const massKg = s.massKg || 1150;
  const radius = s.rotorRadiusM || 4.025;
  const discArea = Math.PI * radius * radius;
  const weightN = massKg * G;
  const vHover = Math.sqrt(weightN / (2 * RHO0 * discArea));
  const tipSpeed = (core.rotorOmega || 0) * radius;
  const loadFactor = clamp((core.thrustN || 0) / weightN, 0, 2.5);
  const airborne = !core.onGround && (core.agl || 0) > 0.25;

  const vrsIntensity = airborne
    ? computeVrsIntensity(-vUp, vHover, vTangential, core.agl || 0, filtered.collective)
    : 0;
  const etlIntensity = airborne
    ? Math.exp(-Math.pow((vTangential - 9.2) / 3.1, 2))
    : 0;
  const rbsIntensity = computeRetreatingBladeStall(vForward, tipSpeed, loadFactor, airborne);

  const rightWorld = quatRotate(q, [1, 0, 0]);
  const bankRightRad = -Math.asin(clamp(rightWorld[1], -1, 1));
  const thrustRatio = (core.thrustN || 0) / weightN;
  const dynamicRolloverRisk = (core.onGround && thrustRatio > 0.55)
    ? clamp((thrustRatio - 0.55) * Math.max(0, Math.abs(bankRightRad) - 0.10) * 6.0, 0, 1)
    : 0;

  return {
    vForward, vRight, vUp, vTangential, loadFactor, airborne, scale: realismScale,
    vrsIntensity, etlIntensity, rbsIntensity, bankRightRad, dynamicRolloverRisk,
  };
}

function applyWaterSurfaceGroundEffect(core, dt, specs, opts) {
  if (!opts?.overWater || !Number.isFinite(opts.visualAgl) || dt <= 0 || !Array.isArray(core.velocity)) return;
  const s = specs || MD500_SPECS;
  const radius = s.rotorRadiusM || 4.025;
  if (opts.visualAgl > radius * 2.5) return;
  const mastH = s.rotorMastHeightM || 1.15;
  const targetIge = groundEffectFactor(Math.max(0, opts.visualAgl) + mastH, radius);
  const prevIge = Number.isFinite(core.groundEffect) && core.groundEffect > 0 ? core.groundEffect : 1;
  if (targetIge <= prevIge + 0.005) return;
  const thrustN = Math.max(0, core.thrustN || 0);
  if (thrustN <= 0) return;
  const massKg = s.massKg || 1150;
  const extraIgeN = thrustN * (targetIge / prevIge - 1);
  const discUp = quatRotate(core.quaternion || [0, 0, 0, 1], [0, 1, 0]);
  core.velocity[0] += (discUp[0] * extraIgeN / massKg) * dt;
  core.velocity[1] += (discUp[1] * extraIgeN / massKg) * dt;
  core.velocity[2] += (discUp[2] * extraIgeN / massKg) * dt;
  core.thrustN = thrustN + extraIgeN;
  core.groundEffect = targetIge;
}

function applyBodyPerturbations(core, state, filtered, terms, dt) {
  if (!Array.isArray(core.velocity) || !Array.isArray(core.angularVelocity)) return;
  const t = state.simTime;
  const s = terms.scale;

  // 1. VRS lift collapse (pulling more collective worsens sink rate) + buffeting
  if (terms.vrsIntensity > 0.01) {
    const sinkAccel = terms.vrsIntensity * (0.48 + 0.92 * filtered.collective) * G * s;
    core.velocity[1] -= sinkAccel * dt;
    const buffet = terms.vrsIntensity * s;
    core.angularVelocity[0] += Math.sin(t * 7.3) * 0.95 * buffet * dt;
    core.angularVelocity[1] += Math.cos(t * 5.1) * 0.55 * buffet * dt;
    core.angularVelocity[2] += Math.sin(t * 8.9 + 1.2) * 1.15 * buffet * dt;
  }

  // 2. ETL transverse-flow right roll + blowback pitch-up + shudder
  if (terms.etlIntensity > 0.02) {
    const etl = terms.etlIntensity * s;
    core.angularVelocity[0] += (0.20 + Math.sin(t * 16.5) * 0.14) * etl * dt;
    core.angularVelocity[2] += (-0.24 + Math.cos(t * 19.0) * 0.14) * etl * dt;
  }

  // 3. Retreating blade stall: nose-up pitch + retreating-side (+Z) roll + shudder
  if (terms.rbsIntensity > 0.01) {
    const rbs = terms.rbsIntensity * s;
    core.angularVelocity[0] += (1.15 + Math.sin(t * 21.0) * 0.35) * rbs * dt;
    core.angularVelocity[2] += (1.35 + Math.cos(t * 23.5) * 0.40) * rbs * dt;
  }

  // 4. Unstabilized hover micro-turbulence & collective-rate cross-coupling (SAS OFF)
  if (terms.airborne && s > 0.5) {
    const hoverWeight = 1 - smoothstep(10, 26, terms.vTangential);
    const gustP = (Math.sin(t * 0.73) * 0.55 + Math.sin(t * 1.91 + 0.8) * 0.45) * 0.13 * hoverWeight;
    const gustR = (Math.cos(t * 0.61 + 1.4) * 0.55 + Math.sin(t * 2.17) * 0.45) * 0.16 * hoverWeight;
    const gustY = Math.sin(t * 0.89 + 2.1) * 0.10 * hoverWeight;
    const colKick = state.collectiveRate * 0.16;
    core.angularVelocity[0] += (gustP + colKick * 0.45) * dt;
    core.angularVelocity[1] += (gustY - colKick * 0.90) * dt;
    core.angularVelocity[2] += (gustR + colKick * 0.65) * dt;
  }

  // 5. Dynamic rollover pivot torque on tilted skid under high collective
  if (terms.dynamicRolloverRisk > 0.01) {
    const rollSign = Math.sign(terms.bankRightRad) || 1;
    core.angularVelocity[2] -= rollSign * terms.dynamicRolloverRisk * 2.4 * s * dt;
  }

  core.angularVelocity[0] = clamp(core.angularVelocity[0], -3.0, 3.0);
  core.angularVelocity[1] = clamp(core.angularVelocity[1], -3.0, 3.0);
  core.angularVelocity[2] = clamp(core.angularVelocity[2], -3.0, 3.0);
}

function updateRotorAndEngineLimits(core, state, filtered, terms, dt) {
  const omegaNom = core.omegaNominal || 51.52;
  const rpmPct = (core.rotorOmega / omegaNom) * 100;
  const torquePct = core.torquePct || 0;

  // Low-RPM aerodynamic blade stall below power-off green arc (~82% NR)
  if (terms.airborne && rpmPct < 82 && filtered.collective > 0.30 && terms.scale > 0.5) {
    const droopSeverity = smoothstep(82, 65, rpmPct) * (filtered.collective - 0.30);
    core.rotorOmega = Math.max(0, core.rotorOmega - droopSeverity * 9.5 * dt);
  }

  // Over-torque (>102%) cumulative transmission/engine stress
  if (torquePct > 102 && core.engineOn) {
    const excess = (torquePct - 102) / 18;
    state.overTorqueStress = clamp(state.overTorqueStress + (0.14 + excess * 0.22) * terms.scale * dt, 0, 1);
  } else {
    state.overTorqueStress = Math.max(0, state.overTorqueStress - 0.16 * dt);
  }

  let overTorqueFailure = false;
  if (state.overTorqueStress >= 1.0 && core.engineOn && terms.scale > 0.5) {
    core.engineOn = false;
    state.overTorqueFailed = true;
    overTorqueFailure = true;
  }

  const updatedRpmPct = (core.rotorOmega / omegaNom) * 100;
  return {
    rpmPct: updatedRpmPct,
    lowRpmAlarm: terms.airborne && updatedRpmPct < 93.5,
    overTorqueCaution: torquePct > 101.5,
    overTorqueStress: state.overTorqueStress,
    overTorqueFailure,
  };
}

export function applyHelicopterRealismStep(core, telemetry, state, filtered, dt, specs = MD500_SPECS, opts = {}) {
  const realismScale = Number.isFinite(opts.realismScale) ? opts.realismScale : 1.0;
  state.simTime += dt;
  if (core.tailRotorFailed) state.tailRotorFailed = true;

  const terms = computeAerodynamicTerms(core, filtered, specs, realismScale);
  applyWaterSurfaceGroundEffect(core, dt, specs, opts);
  applyBodyPerturbations(core, state, filtered, terms, dt);
  const limits = updateRotorAndEngineLimits(core, state, filtered, terms, dt);
  const hardLanding = evaluateHelicopterHardLanding(state, core, telemetry, Boolean(opts.onWater));

  if (Array.isArray(core.velocity)) {
    telemetry.velocity = [...core.velocity];
    telemetry.vsi = core.velocity[1];
    telemetry.ias = Math.hypot(core.velocity[0], core.velocity[2]);
  }
  if (Array.isArray(core.angularVelocity)) {
    telemetry.angularVelocity = [...core.angularVelocity];
  }
  if (Number.isFinite(limits.rpmPct)) {
    telemetry.rotorRpmPct = limits.rpmPct;
  }
  if (Number.isFinite(core.torquePct)) {
    telemetry.torquePct = core.torquePct;
  }
  if (Number.isFinite(core.groundEffect)) {
    telemetry.groundEffect = core.groundEffect;
  }
  telemetry.collectiveInput = filtered.collective;
  telemetry.engineOn = Boolean(core.engineOn);
  telemetry.tailRotorFailed = Boolean(state.tailRotorFailed);

  return {
    sasEnabled: Boolean(core.sasEnabled),
    yawAssist: Boolean(core.yawAssist),
    vrsIntensity: terms.vrsIntensity,
    etlIntensity: terms.etlIntensity,
    rbsIntensity: terms.rbsIntensity,
    dynamicRolloverRisk: terms.dynamicRolloverRisk,
    lowRpmAlarm: limits.lowRpmAlarm,
    overTorqueCaution: limits.overTorqueCaution,
    overTorqueStress: limits.overTorqueStress,
    overTorqueFailure: limits.overTorqueFailure,
    tailRotorFailed: Boolean(state.tailRotorFailed),
    pedalInput: core.pedalInput ?? filtered.rudder ?? 0,
    trimPitch: core.trimPitch ?? 0,
    trimRoll: core.trimRoll ?? 0,
    hardLanding,
  };
}
