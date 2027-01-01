import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import {
  HelicopterPhysics,
  MD500_SPECS,
} from '../src/physics/HelicopterPhysics.js';
import {
  createHelicopterRealismState,
  filterHelicopterInputs,
  computeVrsIntensity,
  computeRetreatingBladeStall,
  evaluateHelicopterHardLanding,
  applyGrazingTailRotorStrike,
  applyHelicopterRealismStep,
  classifyHelicopterImpactStage,
} from '../src/physics/HelicopterRealismCore.js';

function pitchDegFromQuat(q) {
  const [qx, qy, qz, qw] = q;
  const fwdY = 2 * (qy * qz + qw * qx) * -1; // quatRotate(q, [0, 0, -1])[1]
  // Exact quatRotate(q, [0, 0, -1])[1] = -(2*(qy*qz - qw*qx)) = 2*(qw*qx - qy*qz)
  const fy = 2 * (qw * qx - qy * qz);
  void fwdY;
  return Math.asin(Math.max(-1, Math.min(1, fy))) * (180 / Math.PI);
}

describe('HelicopterPhysics enhancements & HelicopterRealismCore', () => {
  it('disengages freewheeling sprag clutch cleanly (0% torque) and avoids hands-off pitch-up climb at 50 m/s col=0', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: 120, z: 0, engineOn: true });
    heli.velocity = [0, 0, -50];
    let maxPitchDeg = -90;
    let maxY = 120;
    for (let i = 0; i < 200; i++) {
      heli.step(0.02, { collective: 0, elevator: 0, aileron: 0, rudder: 0 }, () => 0);
      maxPitchDeg = Math.max(maxPitchDeg, pitchDegFromQuat(heli.quaternion));
      maxY = Math.max(maxY, heli.position[1]);
    }
    const t = heli.getTelemetry();
    assert.ok(maxPitchDeg < 15, `expected T-tail to restrain flapback pitch (< 15°), got ${maxPitchDeg.toFixed(1)}°`);
    assert.ok(maxY < 122, `must not climb meaningfully at 0% collective, got maxY=${maxY.toFixed(1)}m`);
    assert.ok(t.vsi < -4.0, `expected continuous descent at 0% collective, got vsi=${t.vsi.toFixed(2)}`);
    assert.ok(t.rotorRpmPct >= 95 && t.rotorRpmPct <= 108, `expected stable NR, got ${t.rotorRpmPct.toFixed(1)}%`);

    // Steep windmilling descent with engine still running must drop torque to 0% (sprag clutch freewheel)
    const freewheel = new HelicopterPhysics();
    freewheel.reset({ x: 0, y: 300, z: 0, engineOn: true });
    freewheel.velocity = [0, -14, -40];
    for (let i = 0; i < 60; i++) {
      freewheel.step(0.02, { collective: 0, elevator: 0.25, aileron: 0, rudder: 0 }, () => 0);
    }
    const fw = freewheel.getTelemetry();
    assert.equal(fw.torquePct, 0, `expected sprag clutch freewheel 0% torque while windmilling, got ${fw.torquePct.toFixed(1)}%`);
    assert.ok(fw.rotorRpmPct >= 100 && fw.rotorRpmPct <= 114, `expected bounded overspeed NR, got ${fw.rotorRpmPct.toFixed(1)}%`);
  });

  it('removes main engine reaction yaw torque when engine is off (freewheeling)', () => {
    const heliOn = new HelicopterPhysics();
    heliOn.reset({ x: 0, y: 80, z: 0, engineOn: true });
    heliOn.yawAssist = false;
    const heliOff = new HelicopterPhysics();
    heliOff.reset({ x: 0, y: 80, z: 0, engineOn: false });
    heliOff.yawAssist = false;
    for (let i = 0; i < 40; i++) {
      heliOn.step(0.02, { collective: 0.7, elevator: 0, aileron: 0, rudder: 0 }, () => 0);
      heliOff.step(0.02, { collective: 0.7, elevator: 0, aileron: 0, rudder: 0 }, () => 0);
    }
    assert.ok(heliOn.angularVelocity[1] < -0.1, `engine-on should yaw right from torque, got ${heliOn.angularVelocity[1]}`);
    assert.ok(Math.abs(heliOff.angularVelocity[1]) < Math.abs(heliOn.angularVelocity[1]) * 0.25,
      `engine-off should have minimal reaction yaw (off=${heliOff.angularVelocity[1]}, on=${heliOn.angularVelocity[1]})`);
  });

  it('eliminates tail-rotor anti-torque authority when tailRotorFailed is set', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: 60, z: 0, engineOn: true });
    heli.tailRotorFailed = true;
    heli.yawAssist = true; // even if yawAssist was left true, failed tail rotor cannot trim
    for (let i = 0; i < 40; i++) {
      heli.step(0.02, { collective: 0.72, elevator: 0, aileron: 0, rudder: -1.0 }, () => 0);
    }
    const t = heli.getTelemetry();
    assert.equal(t.tailRotorFailed, true);
    assert.ok(heli.angularVelocity[1] < -0.15, `expected unopposed right yaw without tail rotor, got wy=${heli.angularVelocity[1]}`);
  });

  it('makes grazing upright low-sink tail-rotor strike survivable and kills tail rotor authority', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: 1.5, z: 0, engineOn: false });
    heli.angularVelocity = [0.2, 0, 0];
    const state = createHelicopterRealismState(0);
    const tel = heli.getTelemetry();
    tel.vsi = -1.8;

    const grazing = applyGrazingTailRotorStrike(
      heli,
      state,
      { reason: 'tail-rotor-strike', tiltDeg: 18, point: [0, 0, 3.7] },
      tel,
      false
    );
    assert.ok(grazing, 'low-sink upright tail strike should be survivable');
    assert.equal(grazing.firstFailure, true);
    assert.equal(heli.tailRotorFailed, true);
    assert.equal(state.tailRotorFailed, true);
    assert.equal(heli.yawAssist, false);
    assert.ok(heli.angularVelocity[0] < -0.3, `expected nose-down bounce torque, got wx=${heli.angularVelocity[0]}`);

    // Fatal high-sink or steep-tilt tail strike still returns null (handled as crash by caller)
    const fatal = applyGrazingTailRotorStrike(
      heli,
      state,
      { reason: 'tail-rotor-strike', tiltDeg: 55, point: [0, 0, 3.7] },
      { vsi: -1.5 },
      false
    );
    assert.equal(fatal, null);
  });

  it('models VRS, RBS, low-pass input lag, water IGE, low-RPM stall, over-torque failure, and hard landing', () => {
    const state = createHelicopterRealismState(0);
    const f1 = filterHelicopterInputs(state, { collective: 1, elevator: 1, aileron: -1, rudder: 0.5 }, 0.02, true);
    assert.ok(f1.collective > 0 && f1.collective < 0.35, `expected low-pass lag on collective, got ${f1.collective}`);

    const vrsHigh = computeVrsIntensity(6.5, 8.2, 2.0, 25, 0.55);
    const vrsZeroFwd = computeVrsIntensity(6.5, 8.2, 18.0, 25, 0.55);
    const vrsZeroLow = computeVrsIntensity(6.5, 8.2, 2.0, 1.0, 0.55);
    assert.ok(vrsHigh > 0.45, `expected strong VRS in vertical power descent, got ${vrsHigh}`);
    assert.equal(vrsZeroFwd, 0);
    assert.equal(vrsZeroLow, 0);

    const rbsHigh = computeRetreatingBladeStall(72, 200, 1.3, true);
    const rbsLow = computeRetreatingBladeStall(30, 200, 1.0, true);
    assert.ok(rbsHigh > 0.5, `expected RBS at high advance ratio, got ${rbsHigh}`);
    assert.equal(rbsLow, 0);

    // Water-surface IGE restoration when physics ground height was seabed
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: 2.0, z: 0, engineOn: true });
    const tel = heli.step(0.02, { collective: 0.55 }, () => -45); // seabed 45m below water
    const preIge = heli.groundEffect;
    assert.ok(preIge < 1.02, `seabed depth should yield OGE before water restoration, got ${preIge}`);
    applyHelicopterRealismStep(heli, tel, state, { collective: 0.55, elevator: 0, aileron: 0, rudder: 0 }, 0.02, MD500_SPECS, {
      overWater: true,
      visualAgl: 0.6,
      realismScale: 1.0,
    });
    assert.ok(heli.groundEffect > 1.2, `expected water-surface IGE boost > 1.2, got ${heli.groundEffect}`);

    // Over-torque cumulative failure
    const stressState = createHelicopterRealismState(0.9);
    const otHeli = new HelicopterPhysics();
    otHeli.reset({ x: 0, y: 80, z: 0, engineOn: true });
    otHeli.torquePct = 115;
    otHeli.onGround = false;
    otHeli.agl = 80;
    let failed = false;
    for (let i = 0; i < 200; i++) {
      otHeli.torquePct = 115;
      const res = applyHelicopterRealismStep(otHeli, otHeli.getTelemetry(), stressState, { collective: 0.9, elevator: 0, aileron: 0, rudder: 0 }, 0.05);
      if (res.overTorqueFailure) {
        failed = true;
        break;
      }
    }
    assert.equal(failed, true, 'sustained >102% over-torque must trigger engine failure');
    assert.equal(otHeli.engineOn, false);

    // Hard landing evaluator
    const hlState = createHelicopterRealismState(0);
    hlState.prevOnGround = false;
    hlState.prevVsi = -4.5;
    const hard = evaluateHelicopterHardLanding(hlState, { onGround: true, velocity: [0, -0.2, 0] }, { vsi: -0.2 }, false);
    assert.equal(hard?.severity, 'hard');
    hlState.prevOnGround = false;
    hlState.prevVsi = -6.5;
    const crash = evaluateHelicopterHardLanding(hlState, { onGround: true, velocity: [0, -0.2, 0] }, { vsi: -0.2 }, false);
    assert.equal(crash?.severity, 'crash');
  });

  it('classifies helicopter impacts into a 3-stage severity ladder', () => {
    const stage1Tail = classifyHelicopterImpactStage({ reason: 'tail-rotor-strike', sinkRateMps: 4.2, speedMps: 15, tiltDeg: 25 });
    assert.equal(stage1Tail.stage, 1);
    assert.equal(stage1Tail.severity, 'partial-damage');
    assert.equal(stage1Tail.allowIgnition, false);

    const stage2Tail = classifyHelicopterImpactStage({ reason: 'tail-rotor-strike', sinkRateMps: 5.86, speedMps: 16.3, tiltDeg: 29.5 });
    assert.equal(stage2Tail.stage, 2);
    assert.equal(stage2Tail.severity, 'non-explosive-crash');
    assert.equal(stage2Tail.allowIgnition, false);
    assert.ok(stage2Tail.cameraTrauma < 1.0);

    const stage2Hard = classifyHelicopterImpactStage({ reason: 'hard-landing', sinkRateMps: 6.5, speedMps: 8, tiltDeg: 5 });
    assert.equal(stage2Hard.stage, 2);
    assert.equal(stage2Hard.allowIgnition, false);

    const stage3Fast = classifyHelicopterImpactStage({ reason: 'rotor-strike', sinkRateMps: 4.0, speedMps: 32, tiltDeg: 20 });
    assert.equal(stage3Fast.stage, 3);
    assert.equal(stage3Fast.severity, 'explosive-crash');
    assert.equal(stage3Fast.allowIgnition, true);

    const stage3Building = classifyHelicopterImpactStage({ reason: 'building', sinkRateMps: 1, speedMps: 10, tiltDeg: 0 });
    assert.equal(stage3Building.stage, 3);
    assert.equal(stage3Building.allowIgnition, true);
  });
});
