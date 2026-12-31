import { Atmosphere } from './Atmosphere.js';

/**
 * Pure, DOM/WebGL-independent universal water surface contact & hydrodynamics model
 * shared across all aircraft categories (amphibians, fixed-wing landplanes, and
 * helicopters with or without emergency floats).
 */

const G = Atmosphere.G0;
const WATER_DENSITY = 1025;
const RAD_TO_DEG = 180 / Math.PI;

export const WATER_SEABED_OFFSET_M = 45.0;

export const WATER_CONTACT_LIMITS = Object.freeze({
  amphibian: Object.freeze({
    maxSinkRate: 5.5,
    maxSpeedMs: 85,
    minPitchDeg: -8,
    maxPitchDeg: 22,
    maxRollDeg: 18,
  }),
  landplane: Object.freeze({
    maxSinkRate: 4.5,
    maxSpeedMs: 115,
    minPitchDeg: -6,
    maxPitchDeg: 18,
    maxRollDeg: 16,
  }),
  helicopter: Object.freeze({
    maxSinkRate: 4.2,
    maxSpeedMs: 28,
    minPitchDeg: -14,
    maxPitchDeg: 20,
    maxRollDeg: 15,
  }),
  helicopterFloats: Object.freeze({
    maxSinkRate: 4.8,
    maxSpeedMs: 36,
    minPitchDeg: -12,
    maxPitchDeg: 22,
    maxRollDeg: 18,
  }),
});

function clamp(v, lo, hi) {
  return v < lo ? lo : (v > hi ? hi : v);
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

function extractPitchRollDeg(q) {
  const fwd = quatRotate(q, [0, 0, -1]);
  const right = quatRotate(q, [1, 0, 0]);
  return {
    pitchDeg: Math.asin(clamp(fwd[1], -1, 1)) * RAD_TO_DEG,
    rollDeg: -Math.asin(clamp(right[1], -1, 1)) * RAD_TO_DEG,
  };
}

function buildHelicopterProbes(specs) {
  const s = specs || {};
  const hx = Number.isFinite(s.skidHalfTrackX) ? s.skidHalfTrackX : 0.917;
  const sy = Number.isFinite(s.skidBottomY) ? s.skidBottomY : -1.378;
  const fz = Number.isFinite(s.skidFrontZ) ? s.skidFrontZ : -1.752;
  const rz = Number.isFinite(s.skidRearZ) ? s.skidRearZ : 0.607;
  const bellyY = sy + 0.52;
  return Object.freeze([
    Object.freeze({ id: 'skidFL', position: Object.freeze([-hx, sy, fz]), weight: 0.08, kind: 'skid' }),
    Object.freeze({ id: 'skidFR', position: Object.freeze([hx, sy, fz]), weight: 0.08, kind: 'skid' }),
    Object.freeze({ id: 'skidRL', position: Object.freeze([-hx, sy, rz]), weight: 0.08, kind: 'skid' }),
    Object.freeze({ id: 'skidRR', position: Object.freeze([hx, sy, rz]), weight: 0.08, kind: 'skid' }),
    Object.freeze({ id: 'cabinNose', position: Object.freeze([0, bellyY, -1.15]), weight: 0.20, kind: 'hull' }),
    Object.freeze({ id: 'cabinMid', position: Object.freeze([0, bellyY, 0]), weight: 0.28, kind: 'hull' }),
    Object.freeze({ id: 'cabinAft', position: Object.freeze([0, bellyY, 1.15]), weight: 0.20, kind: 'hull' }),
  ]);
}

function buildFixedWingProbes(descriptor) {
  const raw = descriptor?.flight3dOverrides?.bodySupportPoints || descriptor?.bodySupportPoints;
  if (Array.isArray(raw) && raw.length > 0) return raw;
  const g = descriptor?.geometry || {};
  const halfSpan = Math.min(20, (g.wingspanM || 35.8) * 0.35);
  const halfLen = Math.min(22, (g.lengthM || 37.6) * 0.38);
  const bellyY = -(g.gearUpClearanceM || 2.55) * 0.72;
  return Object.freeze([
    Object.freeze({ id: 'nose', position: Object.freeze([0, bellyY, -halfLen]), weight: 0.24, kind: 'hull' }),
    Object.freeze({ id: 'belly', position: Object.freeze([0, bellyY, 0]), weight: 0.34, kind: 'hull' }),
    Object.freeze({ id: 'tail', position: Object.freeze([0, bellyY + 0.6, halfLen]), weight: 0.18, kind: 'hull' }),
    Object.freeze({ id: 'wingL', position: Object.freeze([-halfSpan, bellyY + 0.5, 0]), weight: 0.12, kind: 'hull' }),
    Object.freeze({ id: 'wingR', position: Object.freeze([halfSpan, bellyY + 0.5, 0]), weight: 0.12, kind: 'hull' }),
  ]);
}

export function resolveWaterContactProfile(descriptor, specs) {
  const caps = descriptor?.capabilities || {};
  const isHelicopter = Boolean(caps.isHelicopter);
  const isAmphibious = Boolean(caps.isAmphibious);
  const hasFloats = Boolean(caps.hasFloats || isAmphibious);
  const massKg = specs?.massKg || specs?.mass || (isHelicopter ? 1150 : 66000);
  const limits = isAmphibious
    ? WATER_CONTACT_LIMITS.amphibian
    : (isHelicopter
      ? (hasFloats ? WATER_CONTACT_LIMITS.helicopterFloats : WATER_CONTACT_LIMITS.helicopter)
      : WATER_CONTACT_LIMITS.landplane);
  const probes = isHelicopter ? buildHelicopterProbes(specs) : buildFixedWingProbes(descriptor);

  return Object.freeze({
    isHelicopter,
    isAmphibious,
    hasFloats,
    buoyantHull: !isHelicopter || hasFloats,
    watertight: isAmphibious || hasFloats,
    canTakeoffFromWater: isAmphibious || (isHelicopter && hasFloats),
    massKg,
    limits,
    probes,
    floodRatePerSec: (isAmphibious || hasFloats) ? 0 : (isHelicopter ? 0.10 : 0.045),
    buoyancyScale: hasFloats ? 2.95 : (isHelicopter ? 2.65 : 1.55),
    skidBuoyancyScale: hasFloats ? 1.75 : 0.18,
    verticalDampRatio: isHelicopter ? 1.85 : 1.2,
    horizontalDragAreaM2: isHelicopter ? 3.2 : 14.0,
    capsizeTorqueFactor: (isHelicopter && !hasFloats) ? 0.12 : 0.0,
  });
}

export function createWaterContactState() {
  return {
    onWater: false,
    ditchingContact: false,
    catastrophic: false,
    flooding: 0,
    submersion: 0,
    sprayIntensity: 0,
    timeOnWater: 0,
    stoppedEmitted: false,
    touchdownSinkRate: 0,
    capsizeDir: 1,
    lastWaterY: null,
  };
}

function evaluateWaterEntry(state, metrics, profile, waterY) {
  const lim = profile.limits;
  const fatal = (
    metrics.sinkRate > lim.maxSinkRate
    || metrics.speedMs > lim.maxSpeedMs
    || metrics.pitchDeg < lim.minPitchDeg
    || metrics.pitchDeg > lim.maxPitchDeg
    || Math.abs(metrics.rollDeg) > lim.maxRollDeg
  );
  if (fatal) {
    state.catastrophic = true;
    state.sprayIntensity = 1;
    return {
      type: 'waterCrash',
      sinkRate: metrics.sinkRate,
      speedMs: metrics.speedMs,
      pitchDeg: metrics.pitchDeg,
      rollDeg: metrics.rollDeg,
      isAmphibious: profile.isAmphibious,
      isHelicopter: profile.isHelicopter,
      hasFloats: profile.hasFloats,
      waterY,
    };
  }
  state.ditchingContact = true;
  state.touchdownSinkRate = metrics.sinkRate;
  state.capsizeDir = metrics.rollDeg < 0 ? -1 : 1;
  return {
    type: profile.canTakeoffFromWater ? 'amphibianWaterTouchdown' : 'waterDitching',
    sinkRate: metrics.sinkRate,
    speedMs: metrics.speedMs,
    pitchDeg: metrics.pitchDeg,
    rollDeg: metrics.rollDeg,
    isAmphibious: profile.isAmphibious,
    isHelicopter: profile.isHelicopter,
    waterY,
  };
}

function accumulateProbeForces(body, probes, waterY, profile, flooding, netForce, netMomentBody) {
  const q = body.quaternion;
  const wWorld = quatRotate(q, body.angularVelocity);
  const weightN = profile.massKg * G;
  const buoyancyK = (weightN * profile.buoyancyScale) * Math.max(0.28, 1 - flooding * 0.72);
  const dampC = profile.massKg * profile.verticalDampRatio;
  let submergedCount = 0;
  let maxDepth = 0;

  for (let i = 0; i < probes.length; i++) {
    const probe = probes[i];
    const rWorld = quatRotate(q, probe.position);
    const py = body.position[1] + rWorld[1];
    const depth = waterY - py;
    if (depth <= 0) continue;

    submergedCount++;
    if (depth > maxDepth) maxDepth = depth;
    const w = probe.weight || (1 / probes.length);
    const kindScale = probe.kind === 'skid' ? profile.skidBuoyancyScale : 1.0;

    const vx = body.velocity[0] + (wWorld[1] * rWorld[2] - wWorld[2] * rWorld[1]);
    const vy = body.velocity[1] + (wWorld[2] * rWorld[0] - wWorld[0] * rWorld[2]);
    const vz = body.velocity[2] + (wWorld[0] * rWorld[1] - wWorld[1] * rWorld[0]);

    const depthEff = Math.min(depth, 2.2);
    const fBuoy = buoyancyK * w * kindScale * depthEff;
    const fDampY = -vy * dampC * w * (probe.kind === 'skid' ? 0.55 : 1.15);
    const hSpeed = Math.hypot(vx, vz);
    const dragKindScale = probe.kind === 'skid' ? 0.25 : 1.0;
    const isBowProbe = probe.position[2] < -0.2;
    const fPlaningY = (isBowProbe && hSpeed > 1.5)
      ? Math.min(weightN * 0.45 * w, 0.14 * WATER_DENSITY * (0.45 * w) * hSpeed * hSpeed * clamp(depthEff, 0.2, 1.0))
      : 0;
    const fy = Math.max(0, fBuoy + fDampY + fPlaningY);

    const dragCoeff = 0.5 * WATER_DENSITY * (profile.horizontalDragAreaM2 * w * dragKindScale) * clamp(depthEff, 0.15, 1.5);
    const maxDrag = weightN * 2.4 * w * dragKindScale;
    const dragScale = hSpeed > 1e-3 ? Math.min(maxDrag, dragCoeff * hSpeed * 0.085 + 650 * w * dragKindScale * hSpeed) / hSpeed : 0;
    const fx = -vx * dragScale;
    const fz = -vz * dragScale;

    netForce[0] += fx;
    netForce[1] += fy;
    netForce[2] += fz;

    const dragArmY = probe.kind === 'skid' ? rWorld[1] * 0.35 : rWorld[1] * 0.55;
    const tw = [
      dragArmY * fz - rWorld[2] * fy,
      rWorld[2] * fx - rWorld[0] * fz,
      rWorld[0] * fy - dragArmY * fx,
    ];
    const tb = quatInvRotate(q, tw);
    netMomentBody[0] += tb[0];
    netMomentBody[1] += tb[1];
    netMomentBody[2] += tb[2];
  }

  return { submergedCount, maxDepth };
}

function applyHydrodynamicStep(body, state, profile, waterY, dt) {
  const netForce = [0, 0, 0];
  const netMomentBody = [0, 0, 0];
  const { submergedCount, maxDepth } = accumulateProbeForces(
    body, profile.probes, waterY, profile, state.flooding, netForce, netMomentBody
  );

  const mass = profile.massKg;
  body.velocity[0] += (netForce[0] / mass) * dt;
  body.velocity[1] += (netForce[1] / mass) * dt;
  body.velocity[2] += (netForce[2] / mass) * dt;

  const ixx = body.ixx || mass * 1.1;
  const iyy = body.iyy || mass * 2.2;
  const izz = body.izz || mass * 1.9;
  const waterAngDamp = Math.exp(-3.2 * dt);
  body.angularVelocity[0] = clamp((body.angularVelocity[0] + (netMomentBody[0] / ixx) * dt) * waterAngDamp, -2.2, 2.2);
  body.angularVelocity[1] = clamp((body.angularVelocity[1] + (netMomentBody[1] / iyy) * dt) * waterAngDamp, -2.2, 2.2);
  body.angularVelocity[2] = clamp((body.angularVelocity[2] + (netMomentBody[2] / izz) * dt) * waterAngDamp, -2.2, 2.2);

  if (profile.capsizeTorqueFactor > 0 && state.flooding > 0.22 && state.timeOnWater > 1.8) {
    const rollBias = state.capsizeDir * profile.capsizeTorqueFactor * (state.flooding - 0.15);
    body.angularVelocity[2] = clamp(body.angularVelocity[2] - rollBias * dt, -1.6, 1.6);
  }

  return { submergedCount, maxDepth };
}

export function stepBodyWaterContact(state, body, surface, profile, dt) {
  const events = [];
  if (!surface || !surface.isWater || !Number.isFinite(surface.waterY) || dt <= 0) {
    if (!state.ditchingContact) {
      state.onWater = false;
      state.submersion = 0;
      state.sprayIntensity = 0;
    }
    return {
      onWater: state.onWater,
      events,
      submersion: state.submersion,
      flooding: state.flooding,
      sprayIntensity: state.sprayIntensity,
    };
  }

  const waterY = surface.waterY;
  state.lastWaterY = waterY;
  let lowestProbeY = Infinity;
  for (let i = 0; i < profile.probes.length; i++) {
    const rWorld = quatRotate(body.quaternion, profile.probes[i].position);
    const py = body.position[1] + rWorld[1];
    if (py < lowestProbeY) lowestProbeY = py;
  }

  const maxDepth = waterY - lowestProbeY;
  const touching = maxDepth > 0;
  state.submersion = Math.max(0, maxDepth);
  state.onWater = touching;

  if (!touching) {
    if (state.ditchingContact && maxDepth < -0.6 && profile.canTakeoffFromWater) {
      state.ditchingContact = false;
      state.timeOnWater = 0;
      state.stoppedEmitted = false;
    }
    state.sprayIntensity = 0;
    return { onWater: false, events, submersion: 0, flooding: state.flooding, sprayIntensity: 0 };
  }

  const speedMs = Math.hypot(body.velocity[0], body.velocity[2]);
  const sinkRate = Math.max(0, -body.velocity[1]);
  const { pitchDeg, rollDeg } = extractPitchRollDeg(body.quaternion);

  if (!state.ditchingContact && !state.catastrophic) {
    const entryEv = evaluateWaterEntry(state, { sinkRate, speedMs, pitchDeg, rollDeg }, profile, waterY);
    events.push(entryEv);
    if (entryEv.type === 'waterCrash') {
      return { onWater: true, events, submersion: state.submersion, flooding: state.flooding, sprayIntensity: 1, catastrophic: true };
    }
  }

  state.timeOnWater += dt;
  if (!profile.watertight) {
    state.flooding = clamp(state.flooding + profile.floodRatePerSec * dt, 0, 1);
  }

  applyHydrodynamicStep(body, state, profile, waterY, dt);
  const postSpeed = Math.hypot(body.velocity[0], body.velocity[2]);
  state.sprayIntensity = clamp(postSpeed / 18 + clamp(sinkRate / 4, 0, 1), 0, 1);

  if (postSpeed > 2.5) {
    events.push({ type: 'waterSpray', intensity: state.sprayIntensity, speedMs: postSpeed, waterY });
  }
  if (!profile.canTakeoffFromWater && !state.stoppedEmitted && state.timeOnWater >= 1.2 && postSpeed < 1.8) {
    state.stoppedEmitted = true;
    events.push({ type: 'landingStopped', onWater: true, waterY });
  }

  return {
    onWater: true,
    events,
    submersion: state.submersion,
    flooding: state.flooding,
    sprayIntensity: state.sprayIntensity,
    catastrophic: state.catastrophic,
  };
}

export function computeWaterCrashImpactMetrics(cause, impactKmh, sinkRate, options = {}) {
  const causeText = String(cause || '');
  const isRotorStrike = options.strikePart === 'tail-rotor' || options.strikePart === 'main-rotor';
  const isObstacle = !isRotorStrike && (
    Boolean(options.isObstacle)
    || causeText.includes('building')
    || causeText.includes('obstacle')
    || causeText.includes('건물')
    || causeText.includes('정면')
  );
  const isWater = Boolean(options.isWater)
    || causeText.includes('water')
    || causeText.includes('sea')
    || causeText.includes('바다')
    || causeText.includes('수면')
    || causeText.includes('해상');

  let estimatedG;
  if (options.strikePart === 'tail-rotor') {
    estimatedG = 3.2 + (sinkRate * 1.15) + (impactKmh * 0.032);
  } else if (options.strikePart === 'main-rotor') {
    estimatedG = 5.5 + (sinkRate * 1.45) + (impactKmh * 0.045);
  } else {
    estimatedG = (impactKmh * 0.125) + (sinkRate * 2.1);
    if (isObstacle || (!isWater && (Boolean(options.isImpact) || causeText.includes('collision') || causeText.includes('충돌')))) {
      estimatedG *= 1.4;
    }
    if (isWater && impactKmh > 200) estimatedG *= 1.25;
    if (options.isHelicopter && isWater) estimatedG *= 0.85;
  }
  estimatedG = parseFloat(Math.max(options.strikePart === 'tail-rotor' ? 3.5 : 4.5, estimatedG).toFixed(1));

  const velocityMs = impactKmh / 3.6;
  const totalSpeedMs = Math.hypot(velocityMs, sinkRate || 0);
  const massKg = Number.isFinite(options.massKg) && options.massKg > 0 ? options.massKg : 150000;
  const rawMj = 0.5 * massKg * totalSpeedMs * totalSpeedMs / 1000000;
  const kineticEnergy = rawMj < 10
    ? parseFloat(Math.max(0.05, rawMj).toFixed(2))
    : Math.round(rawMj);

  return { estimatedG, kineticEnergy, isObstacle, isWater };
}
