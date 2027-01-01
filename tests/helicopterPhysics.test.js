import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import {
  HelicopterPhysics,
  MD500_SPECS,
  airDensityAtAltitude,
  groundEffectFactor,
  solveInducedVelocity,
} from '../src/physics/HelicopterPhysics.js';
import { Atmosphere } from '../src/physics/Atmosphere.js';
import { detectRotorStrike } from '../src/physics/md500RotorStrike.js';

describe('HelicopterPhysics (MD 500)', () => {
  it('reuses Atmosphere ISA density model', () => {
    assert.equal(airDensityAtAltitude(0), Atmosphere.getConditions(0).density);
    assert.equal(airDensityAtAltitude(3000), Atmosphere.getConditions(3000).density);
  });

  it('sits stably on its skids at idle collective with engine running', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: -MD500_SPECS.skidBottomY, z: 0, engineOn: true });
    for (let i = 0; i < 200; i++) {
      heli.step(0.02, { collective: 0.05, elevator: 0, aileron: 0, rudder: 0 });
    }
    const t = heli.getTelemetry();
    assert.equal(t.onGround, true);
    assert.ok(t.agl < 0.15, `expected skid contact, got agl=${t.agl}`);
    assert.ok(t.rotorRpmPct > 95 && t.rotorRpmPct < 105, `expected ~100% Nr, got ${t.rotorRpmPct}`);
  });

  it('produces stronger thrust in ground effect than out of ground effect', () => {
    const ige = groundEffectFactor(1.5, MD500_SPECS.rotorRadiusM);
    const oge = groundEffectFactor(30, MD500_SPECS.rotorRadiusM);
    assert.ok(ige > 1.1, `expected noticeable IGE boost, got ${ige}`);
    assert.ok(Math.abs(oge - 1.0) < 0.01, `expected OGE near 1.0, got ${oge}`);
  });

  it('reduces induced velocity in forward flight (effective translational lift)', () => {
    const w = MD500_SPECS.massKg * Atmosphere.G0;
    const area = Math.PI * MD500_SPECS.rotorRadiusM ** 2;
    const viHover = solveInducedVelocity(w, 1.225, area, 0, 0);
    const viForward = solveInducedVelocity(w, 1.225, area, 25, 0);
    assert.ok(viForward < viHover * 0.55, `expected ETL drop: hover=${viHover}, fwd=${viForward}`);
  });

  it('lifts off cleanly when collective exceeds hover estimate', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: -MD500_SPECS.skidBottomY, z: 0, engineOn: true });
    const hvr = heli.hoverCollectiveEstimate(0, 1.5);
    assert.ok(hvr > 0.2 && hvr < 0.85, `hover collective estimate out of range: ${hvr}`);

    for (let i = 0; i < 150; i++) {
      heli.step(0.02, { collective: Math.min(1, hvr + 0.16), elevator: 0, aileron: 0, rudder: -0.25 });
    }
    const t = heli.getTelemetry();
    assert.ok(t.agl > 1.5, `expected climb off skids, got agl=${t.agl}`);
    assert.ok(t.vsi > 0.2, `expected positive VSI, got ${t.vsi}`);
  });

  it('couples collective torque into yaw requiring anti-torque pedal', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: 40, z: 0, engineOn: true });
    heli.yawAssist = false;
    for (let i = 0; i < 40; i++) {
      heli.step(0.02, { collective: 0.72, elevator: 0, aileron: 0, rudder: 0 });
    }
    const noPedalYawRate = heli.angularVelocity[1];
    assert.ok(noPedalYawRate < -0.05, `expected right yaw (-Y) from CCW main rotor torque, got ${noPedalYawRate}`);

    const heliLeftPedal = new HelicopterPhysics();
    heliLeftPedal.reset({ x: 0, y: 40, z: 0, engineOn: true });
    heliLeftPedal.yawAssist = false;
    for (let i = 0; i < 40; i++) {
      heliLeftPedal.step(0.02, { collective: 0.72, elevator: 0, aileron: 0, rudder: -0.8 });
    }
    assert.ok(heliLeftPedal.angularVelocity[1] > noPedalYawRate, 'left pedal must counteract main rotor torque');
  });

  it('captures and clears force trim offsets', () => {
    const heli = new HelicopterPhysics();
    heli.captureForceTrim(-0.4, 0.2);
    assert.ok(heli.trimPitch < 0);
    assert.ok(heli.trimRoll > 0);
    heli.clearForceTrim();
    assert.equal(heli.trimPitch, 0);
    assert.equal(heli.trimRoll, 0);
  });

  it('keeps rotor spinning during engine-off autorotation descent', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: 120, z: 0, engineOn: false });
    heli.rotorOmega = heli.omegaNominal;
    heli.velocity = [0, -8, -18];
    for (let i = 0; i < 80; i++) {
      heli.step(0.02, { collective: 0.08, elevator: 0, aileron: 0, rudder: 0 });
    }
    const t = heli.getTelemetry();
    assert.equal(t.torquePct, 0);
    assert.ok(t.rotorRpmPct > 65, `expected autorotation to sustain rotor RPM, got ${t.rotorRpmPct}`);
  });

  it('maintains realistic inverted drop faster than 1 g freefall without NaN/collapse', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: 120, z: 0, engineOn: true });
    heli.quaternion = [0, 0, 1, 0]; // 180 deg inverted
    for (let i = 0; i < 100; i++) {
      heli.step(0.02, { collective: 0.50, elevator: 0, aileron: 0, rudder: 0 }, () => 0);
    }
    const t = heli.getTelemetry();
    assert.ok(t.velocity[1] < -22, `expected faster-than-1g inverted drop, got vy=${t.velocity[1]}`);
    assert.ok(Number.isFinite(t.thrustN));
  });

  it('lapses turboshaft power at Lukla (~3032m) and droops RPM instead of sustaining 2.25g', () => {
    const heli = new HelicopterPhysics();
    const weight = MD500_SPECS.massKg * Atmosphere.G0;
    heli.reset({ x: 0, y: 3032 - MD500_SPECS.skidBottomY + 0.5, z: 0, engineOn: true });
    const densityRatio = airDensityAtAltitude(3032) / Atmosphere.RHO0;
    const expectedMaxTorquePct = Math.pow(densityRatio, 0.75) * 100;

    let sustainedHighGSteps = 0;
    let maxTorquePct = 0;
    let minRpmPct = 100;
    for (let i = 0; i < 150; i++) {
      const t = heli.step(0.02, { collective: 1.0, elevator: -0.3, aileron: 0, rudder: 0 }, () => 3032);
      if (t.thrustN > weight * 2.2) sustainedHighGSteps++;
      maxTorquePct = Math.max(maxTorquePct, t.torquePct);
      minRpmPct = Math.min(minRpmPct, t.rotorRpmPct);
    }
    assert.equal(sustainedHighGSteps, 0, 'must not sustain >= 2.2g thrust at 3,032 m altitude');
    assert.ok(
      maxTorquePct <= expectedMaxTorquePct + 0.6,
      `expected torque capped near lapsed limit ${expectedMaxTorquePct.toFixed(1)}%, got ${maxTorquePct.toFixed(1)}%`
    );
    assert.ok(minRpmPct < 96, `expected rotor RPM droop under over-collective at altitude, got ${minRpmPct.toFixed(1)}%`);
    const end = heli.getTelemetry();
    assert.ok(Number.isFinite(end.vsi) && end.vsi > 1.0, `expected healthy climb at Lukla, got vsi=${end.vsi}`);
    assert.ok(Math.abs(end.angularVelocity[0]) < 0.45, `expected controllable pitch rate, got wx=${end.angularVelocity[0]}`);
  });

  it('bounds cyclic hub moment response without extreme attitude whip at high collective', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: 120, z: 0, engineOn: true });
    heli.yawAssist = true;
    for (let i = 0; i < 100; i++) {
      heli.step(0.02, { collective: 0.9, elevator: -1.0, aileron: 0, rudder: 0 }, () => 0);
    }
    const wx = Math.abs(heli.angularVelocity[0]);
    assert.ok(wx > 0.2 && wx < 0.75, `expected smooth controllable pitch rate under full cyclic, got wx=${wx.toFixed(3)}`);
  });

  it('applies exact rigid-body Euler gyroscopic coupling (-w x Iw)', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: 200, z: 0, engineOn: false });
    heli.rotorOmega = 0;
    heli.velocity = [0, 0, 0];
    // Pure yaw + roll rate with Izz (2200) < Iyy (2600): gyroX = (Izz - Iyy) * wy * wz < 0 => +wx acceleration
    heli.angularVelocity = [0, 0.8, 0.6];
    heli.step(0.02, { collective: 0, elevator: 0, aileron: 0, rudder: 0 }, () => 0);
    assert.ok(
      heli.angularVelocity[0] > 0.002,
      `expected positive pitch rate from Euler gyroscopic coupling, got wx=${heli.angularVelocity[0]}`
    );
  });

  it('holds steady on a 12% sloped Lukla runway at idle collective for 20s and lifts off cleanly', () => {
    const slope = 0.12;
    const ground = (_x, z) => 2860 + (-z) * slope;
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: 2860 - MD500_SPECS.skidBottomY, z: 0, engineOn: true });
    for (let i = 0; i < 1000; i++) {
      heli.step(0.02, { collective: 0.10, elevator: 0, aileron: 0, rudder: 0 }, ground);
    }
    const q = heli.quaternion;
    const yawDeg = Math.atan2(2 * (q[3] * q[1] + q[0] * q[2]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])) * (180 / Math.PI);
    const rollDeg = Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[0] * q[0] + q[2] * q[2])) * (180 / Math.PI);
    assert.equal(heli.onGround, true);
    assert.ok(heli.ias < 0.01, `expected stationary parked helicopter, got ias=${heli.ias}`);
    assert.ok(Math.abs(yawDeg) < 2.0, `expected minimal yaw drift on slope, got ${yawDeg.toFixed(2)}°`);
    assert.ok(Math.abs(rollDeg) < 1.0, `expected minimal roll drift on slope, got ${rollDeg.toFixed(2)}°`);

    // Smooth liftoff breakaway from sloped runway
    const hvr = heli.hoverCollectiveEstimate(2860, 1.5);
    for (let i = 0; i < 150; i++) {
      heli.step(0.02, { collective: Math.min(1, hvr + 0.15), elevator: 0, aileron: 0, rudder: -0.35 }, ground);
    }
    const after = heli.getTelemetry();
    assert.equal(after.onGround, false);
    assert.ok(after.agl > 1.0, `expected clean liftoff from slope, got agl=${after.agl.toFixed(2)}`);
  });

  it('keeps induced velocity bounded across the vortex-ring descent band', () => {
    const rho = airDensityAtAltitude(2850);
    const area = Math.PI * MD500_SPECS.rotorRadiusM ** 2;
    const w = MD500_SPECS.massKg * 9.80665;
    const vHover = Math.sqrt(w / (2 * rho * area));
    let prev = null;
    for (let vAxial = 0; vAxial >= -25; vAxial -= 1) {
      const vi = solveInducedVelocity(w, rho, area, 5, vAxial, 4);
      assert.ok(Number.isFinite(vi) && vi > 0, `expected finite positive vi at vAxial=${vAxial}, got ${vi}`);
      assert.ok(vi <= vHover * 1.3, `expected bounded VRS vi <= 1.3*vHover (${(vHover * 1.3).toFixed(2)}), got ${vi.toFixed(2)} at vAxial=${vAxial}`);
      if (prev !== null) {
        assert.ok(Math.abs(vi - prev) < 1.5, `expected smooth vi transition at vAxial=${vAxial}: ${prev.toFixed(2)} -> ${vi.toFixed(2)}`);
      }
      prev = vi;
    }
  });

  it('avoids thrust collapse and frame-to-frame gForce oscillation during steep Lukla descent', () => {
    const heli = new HelicopterPhysics();
    const w = MD500_SPECS.massKg * 9.80665;
    heli.reset({ x: 0, y: 2850, z: 0, engineOn: true });
    heli.yawAssist = true;
    heli.velocity = [0, -10, -10];

    let prevG = null;
    for (let i = 0; i < 350; i++) {
      const t = heli.step(0.02, { collective: 0.45, elevator: 0.2, aileron: 0, rudder: 0 }, () => 0);
      const g = t.thrustN / w;
      assert.ok(Number.isFinite(g), `non-finite g at step ${i}`);
      if (i >= 100) {
        assert.ok(g > 0.75, `expected sustained autorotation/descent lift > 0.75g at step ${i}, got ${g.toFixed(3)}g`);
        if (prevG !== null) {
          assert.ok(Math.abs(g - prevG) < 0.05, `expected smooth gForce without oscillation at step ${i}: ${prevG.toFixed(3)} -> ${g.toFixed(3)}`);
        }
      }
      prevG = g;
    }
  });

  it('sustains realistic MD500 autorotation equilibrium with engine off at flat pitch', () => {
    const heli = new HelicopterPhysics();
    const ktToMs = 0.514444;
    const msToFpm = 196.8504;
    const pitchRad = (-5 * Math.PI) / 180;
    heli.reset({ x: 0, y: 1500, z: 0, engineOn: false });
    heli.velocity = [0, -10, -58 * ktToMs];
    heli.rotorOmega = heli.omegaNominal;
    const startY = heli.position[1];
    for (let i = 0; i < 1500; i++) {
      heli.quaternion = [Math.sin(pitchRad / 2), 0, 0, Math.cos(pitchRad / 2)];
      heli.step(0.01, { collective: 0 }, () => -10000);
    }
    const t = heli.getTelemetry();
    const dy = startY - heli.position[1];
    const dx = Math.hypot(heli.position[0], heli.position[2]);
    const glideRatio = dx / dy;
    const vsFpm = t.velocity[1] * msToFpm;
    assert.equal(t.torquePct, 0);
    assert.ok(t.rotorRpmPct > 90, `expected autorotation Nr > 90%, got ${t.rotorRpmPct.toFixed(1)}%`);
    assert.ok(vsFpm > -3200, `expected controlled autorotation sink > -3200 fpm, got ${vsFpm.toFixed(0)} fpm`);
    assert.ok(glideRatio > 2.0, `expected autorotation L/D > 2.0:1, got ${glideRatio.toFixed(2)}:1`);
  });

  it('produces strong flare load factor and rotor spin-up at high forward speed', () => {
    const heli = new HelicopterPhysics();
    const ktToMs = 0.514444;
    const msToFpm = 196.8504;
    const weight = MD500_SPECS.massKg * Atmosphere.G0;
    const flareRad = (35 * Math.PI) / 180;
    heli.reset({ x: 0, y: 100, z: 0, engineOn: false });
    heli.quaternion = [Math.sin(flareRad / 2), 0, 0, Math.cos(flareRad / 2)];
    heli.velocity = [0, -5200 / msToFpm, -100 * ktToMs];
    heli.rotorOmega = heli.omegaNominal;
    heli.thrustN = weight;
    for (let i = 0; i < 20; i++) {
      heli.step(0.01, { collective: 0 }, () => -10000);
    }
    const t = heli.getTelemetry();
    const gLoad = t.thrustN / weight;
    assert.ok(gLoad > 1.8, `expected strong flare load > 1.8g at 100kt, got ${gLoad.toFixed(3)}g`);
    assert.ok(t.rotorRpmPct > 100, `expected flare inflow to spin up rotor > 100%, got ${t.rotorRpmPct.toFixed(1)}%`);
  });

  it('scales descent braking thrust beyond 18 m/s without premature inflow clamping', () => {
    const weight = MD500_SPECS.massKg * Atmosphere.G0;
    const msToFpm = 196.8504;
    const ktToMs = 0.514444;
    const measure = (sinkFpm) => {
      const heli = new HelicopterPhysics();
      heli.reset({ x: 0, y: 500, z: 0, engineOn: false });
      heli.velocity = [0, -sinkFpm / msToFpm, -60 * ktToMs];
      heli.rotorOmega = heli.omegaNominal;
      heli.thrustN = weight;
      for (let i = 0; i < 20; i++) heli.step(0.01, { collective: 0 }, () => -10000);
      return heli.thrustN / weight;
    };
    const g3000 = measure(3000);
    const g6000 = measure(6000);
    assert.ok(
      g6000 - g3000 > 0.5,
      `expected substantial braking lift increase from -3000 to -6000 fpm, got ${g3000.toFixed(3)}g -> ${g6000.toFixed(3)}g`
    );
  });

  it('keeps helicopter above ground after high-pitch tail-rotor-strike crash', () => {
    const heli = new HelicopterPhysics();
    const groundY = 127.84;
    const halfP = (28.59 * Math.PI) / 180 * 0.5;
    const halfR = (1.82 * Math.PI) / 180 * 0.5;
    heli.reset({ x: 0, y: 130.84, z: 0, engineOn: false });
    const q = [Math.sin(halfP), 0, Math.sin(halfR), Math.cos(halfP)];
    const len = Math.hypot(...q);
    heli.quaternion = q.map((v) => v / len);
    heli.velocity = [0, -10.5, 0];
    heli.rotorOmega = 0;

    for (let i = 0; i < 600; i++) {
      const t = heli.step(1 / 60, { collective: 0, elevator: 0, aileron: 0, rudder: 0 }, () => groundY);
      assert.ok(Number.isFinite(t.position[1]), 'position must remain finite');
      assert.ok(
        t.position[1] >= groundY + 0.34,
        `step ${i}: CG dropped below ground clearance (y=${t.position[1].toFixed(3)}, ground=${groundY})`
      );
    }
    const final = heli.getTelemetry();
    assert.equal(final.onGround, true);
    assert.ok(final.position[1] > groundY + 0.5, `expected settled CG above terrain, got ${final.position[1] - groundY}`);
  });

  it('supports inverted helicopter on cabin roof/mast above terrain without tunneling to skids', () => {
    const heli = new HelicopterPhysics();
    const groundY = 42.0;
    heli.reset({ x: 0, y: groundY + 5.0, z: 0, engineOn: false });
    heli.quaternion = [0, 0, 1, 0]; // 180 deg inverted
    heli.rotorOmega = 0;

    for (let i = 0; i < 360; i++) {
      const t = heli.step(1 / 60, { collective: 0 }, () => groundY);
      assert.ok(
        t.position[1] >= groundY + 0.34,
        `step ${i}: inverted CG tunneled underground (rel=${(t.position[1] - groundY).toFixed(3)}m)`
      );
    }
    const final = heli.getTelemetry();
    assert.equal(final.onGround, true);
    assert.ok(
      final.position[1] - groundY > 0.7,
      `expected inverted roof equilibrium > 0.7m above ground, got ${(final.position[1] - groundY).toFixed(3)}m`
    );
  });

  it('keeps airframe above sloped terrain and works for custom rotorcraft specs', () => {
    const customSpecs = {
      ...MD500_SPECS,
      id: 'CUSTOM_HELI',
      massKg: 2400,
      skidBottomY: -1.6,
      skidHalfTrackX: 1.2,
      skidFrontZ: -2.2,
      skidRearZ: 0.9,
      rotorMastHeightM: 1.5,
      tailRotorArmM: 5.8,
      skidSpringK: 85000,
      skidDamperC: 14000,
    };
    const heli = new HelicopterPhysics(customSpecs);
    const slopeGround = (x, z) => 200 + x * 0.25 - z * 0.1;
    heli.reset({ x: 0, y: slopeGround(0, 0) + 4.0, z: 0, engineOn: false });
    heli.quaternion = [0, 0, 0.9239, 0.3827]; // ~135 deg rolled
    heli.rotorOmega = 0;
    heli.velocity = [2, -6, -1];

    for (let i = 0; i < 300; i++) {
      const t = heli.step(1 / 60, { collective: 0 }, slopeGround);
      const localG = slopeGround(t.position[0], t.position[2]);
      assert.ok(Number.isFinite(t.position[1]));
      assert.ok(
        t.position[1] >= localG + 0.34,
        `step ${i}: sloped crash sank below terrain (rel=${(t.position[1] - localG).toFixed(3)}m)`
      );
    }
  });

  it('slides upright on paved runway but snags and rolls over on rough unpaved terrain', () => {
    const runSlide = (onRunway, vx, vz) => {
      const heli = new HelicopterPhysics();
      heli.reset({ x: 0, y: -MD500_SPECS.skidBottomY + 0.08, z: 0, headingRad: 0, engineOn: true });
      heli.velocity = [vx, -1.5, vz];
      let maxSnag = 0;
      let strike = null;
      let maxGroundG = 0;
      let touchdownSink = null;
      for (let i = 0; i < 360; i++) {
        const t = heli.step(1 / 120, { collective: 0.05 }, () => 0, () => onRunway);
        if (t.skidSnagIntensity > maxSnag) maxSnag = t.skidSnagIntensity;
        if (t.groundLoadG > maxGroundG) maxGroundG = t.groundLoadG;
        if (touchdownSink === null && Number.isFinite(t.touchdownSinkRate)) touchdownSink = t.touchdownSinkRate;
        if (!strike) strike = detectRotorStrike(t, () => 0, MD500_SPECS);
      }
      return { maxSnag, strike, maxGroundG, touchdownSink };
    };

    const pavedFwd = runSlide(true, 0, -20);
    const roughFwd = runSlide(false, 0, -20);
    assert.equal(pavedFwd.maxSnag, 0);
    assert.equal(pavedFwd.strike, null);
    assert.ok(pavedFwd.touchdownSink > 1.2);
    assert.ok(pavedFwd.maxGroundG > 1.5);

    assert.ok(roughFwd.maxSnag > 0.4, `expected snagging on rough terrain, got ${roughFwd.maxSnag}`);
    assert.ok(roughFwd.strike !== null, 'expected nose-over/rollover rotor strike on fast rough-ground landing');

    const pavedCrab = runSlide(true, 8, -10);
    const roughCrab = runSlide(false, 8, -10);
    assert.equal(pavedCrab.strike, null);
    assert.ok(roughCrab.strike !== null, 'expected dynamic rollover on fast rough-ground crab landing');
  });

  it('reports real specificForceG and touchdownSinkRate on hard vertical contact', () => {
    const heli = new HelicopterPhysics();
    heli.reset({ x: 0, y: -MD500_SPECS.skidBottomY + 0.5, z: 0, engineOn: true });
    heli.velocity = [0, -4.5, 0];
    let peakSpecG = 0;
    let tdSink = null;
    for (let i = 0; i < 120; i++) {
      const t = heli.step(1 / 120, { collective: 0.05 }, () => 0, () => true);
      if (t.specificForceG > peakSpecG) peakSpecG = t.specificForceG;
      if (tdSink === null && Number.isFinite(t.touchdownSinkRate)) tdSink = t.touchdownSinkRate;
    }
    assert.ok(tdSink !== null && tdSink > 4.0, `expected touchdownSinkRate > 4.0 m/s, got ${tdSink}`);
    assert.ok(peakSpecG > 3.0, `expected specificForceG spike > 3.0g, got ${peakSpecG}`);
  });
});
