import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { MD500_SPECS } from '../src/physics/HelicopterPhysics.js';
import {
  WATER_CONTACT_LIMITS,
  WATER_SEABED_OFFSET_M,
  resolveWaterContactProfile,
  createWaterContactState,
  stepBodyWaterContact,
  computeWaterCrashImpactMetrics,
} from '../src/physics/WaterContact.js';

describe('WaterContact universal hydrodynamics', () => {
  it('resolves distinct profiles for amphibian, landplane, skid helicopter, and float helicopter', () => {
    const amp = resolveWaterContactProfile({ capabilities: { isAmphibious: true } }, { massKg: 1450 });
    const jet = resolveWaterContactProfile({ capabilities: {} }, { massKg: 66000 });
    const heli = resolveWaterContactProfile({ capabilities: { isHelicopter: true } }, MD500_SPECS);
    const heliFloats = resolveWaterContactProfile({ capabilities: { isHelicopter: true, hasFloats: true } }, MD500_SPECS);

    assert.equal(amp.watertight, true);
    assert.equal(amp.canTakeoffFromWater, true);
    assert.equal(amp.floodRatePerSec, 0);
    assert.equal(amp.limits, WATER_CONTACT_LIMITS.amphibian);

    assert.equal(jet.watertight, false);
    assert.equal(jet.canTakeoffFromWater, false);
    assert.ok(jet.floodRatePerSec > 0);

    assert.equal(heli.watertight, false);
    assert.equal(heli.canTakeoffFromWater, false);
    assert.ok(heli.capsizeTorqueFactor > 0);

    assert.equal(heliFloats.watertight, true);
    assert.equal(heliFloats.canTakeoffFromWater, true);
    assert.equal(heliFloats.capsizeTorqueFactor, 0);
    assert.equal(WATER_SEABED_OFFSET_M, 45.0);
  });

  it('supports survivable ditching with buoyancy, drag, flooding, and landingStopped emission', () => {
    const profile = resolveWaterContactProfile({ capabilities: { isHelicopter: true } }, MD500_SPECS);
    const state = createWaterContactState();
    const body = {
      position: [0, 1.0, 0], // skids at -0.378m -> submerged 0.378m in waterY=0
      velocity: [0, -2.1, -9.0],
      quaternion: [0, 0, 0, 1],
      angularVelocity: [0, 0, 0],
      ixx: MD500_SPECS.ixx,
      iyy: MD500_SPECS.iyy,
      izz: MD500_SPECS.izz,
    };

    const first = stepBodyWaterContact(state, body, { isWater: true, waterY: 0 }, profile, 0.02);
    assert.equal(first.onWater, true);
    assert.equal(first.catastrophic, false);
    assert.equal(first.events.some((e) => e.type === 'waterDitching'), true);

    let stopped = false;
    for (let i = 0; i < 200; i++) {
      body.velocity[1] -= 9.80665 * 0.02;
      const r = stepBodyWaterContact(state, body, { isWater: true, waterY: 0 }, profile, 0.02);
      body.position[0] += body.velocity[0] * 0.02;
      body.position[1] += body.velocity[1] * 0.02;
      body.position[2] += body.velocity[2] * 0.02;
      if (r.events.some((e) => e.type === 'landingStopped')) stopped = true;
    }
    assert.equal(stopped, true, 'ditched helicopter should decelerate and emit landingStopped');
    assert.ok(state.flooding > 0.2, `expected non-watertight helicopter flooding, got ${state.flooding}`);
    assert.ok(body.position[1] > -5, `buoyancy should prevent immediate sinking, got y=${body.position[1]}`);
  });

  it('triggers catastrophic waterCrash when impact exceeds structural ditching limits', () => {
    const profile = resolveWaterContactProfile({ capabilities: { isHelicopter: true } }, MD500_SPECS);
    const state = createWaterContactState();
    const body = {
      position: [0, 1.0, 0],
      velocity: [0, -8.5, -10.0], // exceeds 4.2 m/s helicopter maxSinkRate
      quaternion: [0, 0, 0, 1],
      angularVelocity: [0, 0, 0],
    };
    const res = stepBodyWaterContact(state, body, { isWater: true, waterY: 0 }, profile, 0.02);
    assert.equal(res.catastrophic, true);
    assert.equal(res.events[0]?.type, 'waterCrash');
  });

  it('computes calibrated crash impact metrics for water, tail-rotor, and main-rotor strikes', () => {
    const tail = computeWaterCrashImpactMetrics('tail-rotor water strike', 25, 1.5, {
      strikePart: 'tail-rotor',
      isWater: true,
      isHelicopter: true,
      massKg: 1150,
    });
    const heavyJet = computeWaterCrashImpactMetrics('building collision', 300, 12, {
      isObstacle: true,
      massKg: 66000,
    });
    assert.ok(tail.estimatedG >= 3.5 && tail.estimatedG < 10, `expected moderate tail-rotor G, got ${tail.estimatedG}`);
    assert.ok(tail.kineticEnergy < 1.0, `expected realistic 1150kg helicopter KE < 1 MJ, got ${tail.kineticEnergy}`);
    assert.ok(heavyJet.estimatedG > 40 && heavyJet.kineticEnergy > 200);
  });
});
