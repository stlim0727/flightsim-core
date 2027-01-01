import { Atmosphere } from './Atmosphere.js';

/**
 * Pure, DOM/WebGL-independent continuous physics model for the MD 500 helicopter.
 *
 * Coordinate frame (matches Flight3d / flightsim-core world/body convention):
 *   +X = starboard (right)
 *   +Y = up
 *   -Z = forward (nose)
 *
 * Rotation / sign conventions (right-handed):
 *   pitch (+X): nose up
 *   yaw   (+Y): nose left (CCW viewed from above)
 *   roll  (+Z): bank left
 *
 * US helicopter convention (MD 500):
 *   Main rotor spins CCW viewed from above -> angular velocity along +Y.
 *   Reaction torque turns fuselage CW viewed from above (nose RIGHT, -Y).
 *   Increasing collective increases torque -> requires more LEFT pedal (-rudder -> +Y yaw).
 */

const G = Atmosphere.G0;

export const MD500_SPECS = Object.freeze({
  id: 'MD500',
  name: 'MD 500',
  massKg: 1150,            // Typical takeoff weight (empty 672 kg, MTOW 1361 kg)
  ixx: 1100,               // Roll/pitch inertia estimates (kg·m²)
  iyy: 2600,               // Yaw inertia
  izz: 2200,
  rotorRadiusM: 4.025,     // 8.05 m diameter, 5 blades
  rotorBlades: 5,
  rotorNominalRpm: 492,    // 100% Nr
  rotorInertiaKgM2: 320,   // Main rotor rotational inertia
  rotorMastHeightM: 1.15,  // Local Y of rotor hub above CG
  tailRotorArmM: 4.73,     // Distance aft of CG to tail rotor
  tailRotorRadiusM: 0.81,
  tailRotorNominalRpm: 2948,
  maxEnginePowerW: 313000, // Allison 250-C20B (~420 shp)
  bladeLiftSlope: 5.7,     // Cl_alpha (per rad)
  bladeChordM: 0.171,
  bladeCd0: 0.011,
  collectiveMinRad: 0.015, // ~ 0.86 deg (flat pitch for MD500 autorotation)
  collectiveMaxRad: 0.245, // ~ 14.0 deg
  cyclicMaxTiltRad: 0.145, // ~ 8.3 deg rotor disc tilt
  // Fuselage equivalent flat-plate drag areas (m²)
  dragAreaFrontM2: 1.65,
  dragAreaSideM2: 4.2,
  dragAreaVerticalM2: 5.4,
  // Skid contact geometry (local body frame, metres)
  skidBottomY: -1.378,
  skidHalfTrackX: 0.917,
  skidFrontZ: -1.752,
  skidRearZ: 0.607,
  skidSpringK: 42000,      // N/m per corner (4 corners)
  skidDamperC: 6800,       // N·s/m per corner
});

/** Standard ISA air density (kg/m³) from geometric altitude (m) via Atmosphere. */
export function airDensityAtAltitude(altM) {
  return Atmosphere.getConditions(altM).density;
}

/** Smooth Cheeseman-Bennett In-Ground-Effect thrust multiplier. */
export function groundEffectFactor(heightAboveGroundM, rotorRadiusM = MD500_SPECS.rotorRadiusM) {
  const z = Math.max(rotorRadiusM * 0.42, heightAboveGroundM);
  const ratio = rotorRadiusM / (4 * z);
  const denom = Math.max(0.72, 1 - ratio * ratio);
  return 1 / denom;
}

/** Solve Glauert momentum-theory induced velocity (m/s) for a rotor disc. */
export function solveInducedVelocity(thrustN, rho, discAreaM2, vTangential, vAxial, iterations = 8) {
  if (thrustN <= 0 || rho <= 0 || discAreaM2 <= 0) return 0;
  const vHover = Math.sqrt(thrustN / (2 * rho * discAreaM2));
  // Smooth lower bound prevents the vortex-ring singularity where (vAxial + vi) -> 0
  // at low forward speed and steep descent rates (-2*vHover < vAxial < 0).
  const vrsFloor = vHover * 0.85;
  let vi = vHover;
  for (let i = 0; i < iterations; i++) {
    const vRaw = Math.hypot(vTangential, vAxial + vi);
    // In normal climb/hover (vAxial >= 0) exact Glauert holds; in descent smoothly
    // transition into the vortex-ring fairing so vi stays bounded and continuous.
    const descentBlend = vAxial < 0 ? clamp(-vAxial / Math.max(1e-3, vHover), 0, 1) : 0;
    const vMin = Math.max(0.25, vrsFloor * descentBlend);
    const vTotal = Math.sqrt(vRaw * vRaw + vMin * vMin * (1 - clamp(vTangential / (vHover * 1.5), 0, 1)));
    const target = thrustN / (2 * rho * discAreaM2 * Math.max(0.25, vTotal));
    vi = 0.55 * vi + 0.45 * target;
  }
  return vi;
}

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

/** Rotate a vector (x, y, z) by quaternion q = [x, y, z, w]. */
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

/** Rotate a vector by the conjugate (inverse) of unit quaternion q. */
function quatInvRotate(q, v) {
  return quatRotate([-q[0], -q[1], -q[2], q[3]], v);
}

/** Multiply two quaternions a * b. */
function quatMul(a, b) {
  return [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  ];
}

function quatNormalize(q) {
  const len = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / len, q[1] / len, q[2] / len, q[3] / len];
}

/**
 * Derive symmetric airframe / hull ground contact points from rotorcraft specs
 * so rolled, inverted, nose-over, or tail-struck airframes rest above terrain
 * instead of tunneling through until the skids catch from underneath.
 */
export function buildAirframeContactPoints(specs = MD500_SPECS) {
  if (Array.isArray(specs.airframeContactPoints) && specs.airframeContactPoints.length > 0) {
    return specs.airframeContactPoints.map((pt) => [pt[0], pt[1], pt[2]]);
  }
  const hx = Math.max(0.5, (specs.skidHalfTrackX ?? 0.9) * 0.85);
  const noseZ = (specs.skidFrontZ ?? -1.75) * 1.1;
  const aftZ = (specs.skidRearZ ?? 0.6) * 1.15;
  const bellyY = (specs.skidBottomY ?? -1.38) * 0.5;
  const roofY = Math.max(0.65, (specs.rotorMastHeightM ?? 1.15) * 0.88);
  const midY = (bellyY + roofY) * 0.5;
  const mastY = Math.max(roofY, specs.rotorMastHeightM ?? 1.15);
  const tailZ = (specs.tailRotorArmM ?? 4.73) * 0.92;
  const tailY = Math.max(0.05, roofY * 0.15);
  return [
    // Cabin roof & mast ring (supports inverted / rolled airframe)
    [-hx, roofY, noseZ * 0.45],
    [hx, roofY, noseZ * 0.45],
    [-hx, roofY, aftZ * 0.7],
    [hx, roofY, aftZ * 0.7],
    [0, mastY, 0],
    // Cabin shoulders & nose (prevents side-roll & nose-over tunneling)
    [-hx, midY, 0],
    [hx, midY, 0],
    [0, midY * 0.4, noseZ * 1.15],
    // Cabin belly (protects against hard skid collapse / steep slopes)
    [-hx, bellyY, noseZ * 0.5],
    [hx, bellyY, noseZ * 0.5],
    [-hx, bellyY, aftZ * 0.75],
    [hx, bellyY, aftZ * 0.75],
    // Tail boom / aft fin (catches high nose-up tail strikes)
    [0, tailY, tailZ],
    [0, tailY + 0.55, tailZ],
  ];
}

export class HelicopterPhysics {
  constructor(specs = MD500_SPECS) {
    this.specs = specs;
    this.discArea = Math.PI * specs.rotorRadiusM * specs.rotorRadiusM;
    this.solidity = (specs.rotorBlades * specs.bladeChordM) / (Math.PI * specs.rotorRadiusM);
    this.omegaNominal = (specs.rotorNominalRpm * 2 * Math.PI) / 60;
    this._airframeContacts = buildAirframeContactPoints(specs);
    this.reset();
  }

  reset({ x = 0, y = -this.specs.skidBottomY, z = 0, headingRad = 0, engineOn = true } = {}) {
    this.position = [x, y, z];
    this.velocity = [0, 0, 0];          // World m/s
    this.angularVelocity = [0, 0, 0];   // Body rad/s (pitchRate, yawRate, rollRate)
    const half = headingRad * 0.5;
    this.quaternion = [0, Math.sin(half), 0, Math.cos(half)];

    // Rotor & engine state
    this.engineOn = engineOn;
    this.rotorOmega = engineOn ? this.omegaNominal : 0;
    this.mainRotorAngle = 0;
    this.tailRotorAngle = 0;
    this.torquePct = 0;
    this.thrustN = 0;
    this.inducedVelocity = 0;
    this.groundEffect = 1.0;
    this.onGround = true;

    // Force trim offsets (cyclic neutral point)
    this.trimPitch = 0;
    this.trimRoll = 0;

    // Optional real-world stability augmentation (angular rate damping only)
    this.sasEnabled = true;

    // Optional anti-torque pedal assist for mobile thumbs (false = pure manual)
    this.yawAssist = false;

    // Tail-rotor loss-of-effectiveness / failure state (e.g. grazing tail-rotor strike)
    this.tailRotorFailed = false;

    // Tangential contact-patch shear displacement per skid corner (m, world XZ)
    this._skidShear = [
      [0, 0],
      [0, 0],
      [0, 0],
      [0, 0],
    ];
    this._airframeShear = this._airframeContacts.map(() => [0, 0]);

    // Cached flight telemetry
    this.ias = 0;       // m/s
    this.vsi = 0;       // m/s
    this.agl = Math.max(0, y + this.specs.skidBottomY);
    this.collectiveInput = 0;
    this.pitchCyclic = 0;
    this.rollCyclic = 0;
    this.pedalInput = 0;
    this._prevOnGround = true;
    this._prevVsi = 0;
    this.touchdownSinkRate = null;
    this.groundForceWorld = [0, 0, 0];
    this.specificForceG = 1.0;
    this.groundLoadG = 0;
    this.skidSnagIntensity = 0;
    this.surfaceOnRunway = true;
  }

  /** Set force trim to current cyclic deflection (so pilot can release stick). */
  captureForceTrim(elevator, aileron) {
    this.trimPitch = clamp(this.trimPitch + elevator * 0.65, -0.75, 0.75);
    this.trimRoll = clamp(this.trimRoll + aileron * 0.65, -0.75, 0.75);
  }

  clearForceTrim() {
    this.trimPitch = 0;
    this.trimRoll = 0;
  }

  /**
   * Estimate the collective input [0..1] needed to hover at the given altitude
   * and height above ground. Derived from the exact same rotor thrust equation
   * so mobile/HUD reference marks stay physically consistent.
   */
  hoverCollectiveEstimate(altM = 0, heightAboveGroundM = 50) {
    const s = this.specs;
    const rho = airDensityAtAltitude(altM);
    const tipSpeed = this.omegaNominal * s.rotorRadiusM;
    const ige = groundEffectFactor(heightAboveGroundM, s.rotorRadiusM);
    const targetThrust = (s.massKg * G) / ige;
    const ct = targetThrust / (rho * this.discArea * tipSpeed * tipSpeed);
    const vi = Math.sqrt(targetThrust / (2 * rho * this.discArea));
    const inflow = vi / tipSpeed;
    // Ct ≈ (sigma * a / 2) * (theta_0 / 3 - inflow / 2)
    const theta0 = 3 * ((2 * ct) / (this.solidity * s.bladeLiftSlope) + inflow * 0.5);
    return clamp((theta0 - s.collectiveMinRad) / (s.collectiveMaxRad - s.collectiveMinRad), 0, 1);
  }

  /**
   * Advance the helicopter state by dt seconds (clamped for stability).
   *
   * @param {number} dt - Timestep in seconds
   * @param {object} inputs - { collective [0..1], elevator [-1..1], aileron [-1..1], rudder [-1..1] }
   *   elevator > 0: pull back (nose up / decelerate)
   *   aileron  > 0: stick right (bank right / drift right)
   *   rudder   > 0: right pedal (nose right / yaw -Y)
   * @param {function} [groundHeightAt] - (x, z) => ground elevation in metres
   * @param {function|null} [surfaceAt] - optional (x, z) => boolean (true = paved runway) | { onRunway, mu, roughness }
   */
  step(dt, inputs = {}, groundHeightAt = () => 0, surfaceAt = null) {
    const s = this.specs;
    const h = clamp(dt, 0, 0.05);
    if (h <= 0) return this.getTelemetry();

    const collective = clamp(inputs.collective ?? 0, 0, 1);
    const rawElev = clamp(inputs.elevator ?? 0, -1, 1);
    const rawAil = clamp(inputs.aileron ?? 0, -1, 1);
    const rawRudder = clamp(inputs.rudder ?? 0, -1, 1);

    this.collectiveInput = collective;
    // Total cyclic = pilot stick + force trim
    const elev = clamp(rawElev + this.trimPitch, -1, 1);
    const ail = clamp(rawAil + this.trimRoll, -1, 1);
    this.pitchCyclic = elev;
    this.rollCyclic = ail;

    const altM = this.position[1];
    const groundY = groundHeightAt(this.position[0], this.position[2]);
    const agl = Math.max(0, this.position[1] + s.skidBottomY - groundY);
    this.agl = agl;

    const rho = airDensityAtAltitude(altM);
    const omega = this.rotorOmega;
    const tipSpeed = omega * s.rotorRadiusM;

    // Velocity in body frame
    const vBody = quatInvRotate(this.quaternion, this.velocity);
    const vForward = -vBody[2]; // + forward
    const vRight = vBody[0];
    const vUp = vBody[1];
    const vTangential = Math.hypot(vForward, vRight);

    // Collective blade pitch (radians)
    const theta0 = s.collectiveMinRad + collective * (s.collectiveMaxRad - s.collectiveMinRad);

    // In-ground-effect multiplier (smoothly approaches 1.0 out of ground effect)
    const ige = groundEffectFactor(agl + s.rotorMastHeightM, s.rotorRadiusM);
    this.groundEffect = ige;

    // Blade-element / momentum-theory thrust and induced velocity
    let thrustN = Math.max(0, this.thrustN);
    let inducedV = Math.max(0, this.inducedVelocity);
    if (tipSpeed > 2.0) {
      const qTerm = rho * this.discArea * tipSpeed * tipSpeed;
      const maxThrustN = s.massKg * G * 2.25;
      // Keep gentle saturation for positive axial inflow (climb / inverted drop) so
      // blade thrust does not collapse unrealistically, while allowing high upward
      // inflow during steep autorotation descents and flares.
      const effectiveVUp = vUp < 0
        ? Math.tanh(vUp / 42.0) * 42.0
        : Math.tanh(vUp / 18.0) * 18.0;
      const mu = vTangential / Math.max(1.0, tipSpeed);
      const muLiftFactor = 1.0 + 1.5 * mu * mu;
      for (let i = 0; i < 6; i++) {
        const inflow = (effectiveVUp + inducedV) / Math.max(1.0, tipSpeed);
        const ctRaw = (this.solidity * s.bladeLiftSlope * 0.5) * ((theta0 / 3) * muLiftFactor - inflow * 0.5);
        const ct = Math.max(-0.004, ctRaw);
        const targetThrust = ct * qTerm * (ct >= 0 ? ige : 1.0);
        thrustN = i === 0 ? targetThrust : 0.5 * thrustN + 0.5 * targetThrust;
        const targetVi = solveInducedVelocity(Math.max(0, thrustN), rho, this.discArea, vTangential, effectiveVUp, 4);
        inducedV = 0.5 * inducedV + 0.5 * targetVi;
      }
      thrustN = clamp(thrustN, -s.massKg * G * 0.65, maxThrustN);
    } else {
      thrustN = 0;
      inducedV = 0;
    }
    this.thrustN = thrustN;
    this.inducedVelocity = inducedV;

    // Aerodynamic torque absorbed by main rotor (induced + climb + profile + tail/drivetrain losses)
    const inducedFactor = 1.15;
    const inducedPowerW = thrustN * Math.max(0, inducedFactor * inducedV + Math.max(0, vUp));
    const profilePowerW = rho * this.discArea * tipSpeed * tipSpeed * tipSpeed * (this.solidity * s.bladeCd0 / 8);
    // In autorotation descent (vUp < 0), upward flow through the disc drives the rotor.
    // Self-limit windmilling as tip speed rises above nominal (smaller inflow angle atan(v/wr))
    // so steady autorotation stabilizes cleanly without artificial overspeed runaway.
    const dragPowerW = inducedPowerW + profilePowerW;
    const rpmRatio = omega / Math.max(1.0, this.omegaNominal);
    const inflowAngleGain = clamp((1.07 - rpmRatio) / 0.07, 0.35, 1.35);
    const autoDrivePowerW = vUp < -0.5
      ? Math.min(dragPowerW * 1.45, -vUp * Math.max(0, thrustN) * 0.72 * inflowAngleGain)
      : 0;
    const drivetrainEfficiency = 0.88; // Tail rotor + transmission overhead
    const netAeroLoadPowerW = (dragPowerW - autoDrivePowerW) / drivetrainEfficiency;
    const rotorLoadPowerW = Math.max(0, netAeroLoadPowerW);
    const rotorTorqueNm = omega > 1.0 ? rotorLoadPowerW / omega : 0;
    const netAeroLoadTorqueNm = omega > 1.0 ? netAeroLoadPowerW / omega : 0;

    // Engine turboshaft governor with ISA density lapse and freewheeling sprag clutch (0 W floor)
    const densityRatio = clamp(rho / Atmosphere.RHO0, 0.15, 1.0);
    const availableEnginePowerW = s.maxEnginePowerW * Math.pow(densityRatio, 0.75);
    let enginePowerW = 0;
    if (this.engineOn) {
      const rpmErr = this.omegaNominal - omega;
      const governorDemand = rotorLoadPowerW + rpmErr * 82000;
      enginePowerW = clamp(governorDemand, 0, availableEnginePowerW);
      this.torquePct = clamp((enginePowerW / s.maxEnginePowerW) * 100, 0, 125);
    } else {
      this.torquePct = 0;
    }
    const engineTorqueNm = omega > 2.0 ? enginePowerW / omega : (this.engineOn && enginePowerW > 0 ? 1400 : 0);

    // Integrate rotor angular speed (freewheeling clutch: engine only adds torque when driving)
    const netRotorTorque = engineTorqueNm - netAeroLoadTorqueNm - omega * 1.4;
    this.rotorOmega = clamp(omega + (netRotorTorque / s.rotorInertiaKgM2) * h, 0, this.omegaNominal * 1.18);
    this.mainRotorAngle = (this.mainRotorAngle + this.rotorOmega * h) % (Math.PI * 2);
    this.tailRotorAngle = (this.tailRotorAngle + this.rotorOmega * (s.tailRotorNominalRpm / s.rotorNominalRpm) * h) % (Math.PI * 2);

    // Cyclic tilts the main rotor disc in body frame
    const tiltPitch = elev * s.cyclicMaxTiltRad;
    const tiltRoll = ail * s.cyclicMaxTiltRad;
    const sinP = Math.sin(tiltPitch);
    const sinR = Math.sin(tiltRoll);
    const cosDisc = Math.sqrt(Math.max(0.5, 1 - sinP * sinP - sinR * sinR));

    const fRotorX = thrustN * sinR;
    const fRotorY = thrustN * cosDisc;
    const fRotorZ = thrustN * sinP;

    // Articulated 5-blade hub moment scales moderately with thrust load factor
    const loadFactor = clamp(thrustN / (s.massKg * G), 0, 2.0);
    const hubMomentScale = 0.8 + 0.25 * loadFactor;
    let mPitch = elev * 2800 * hubMomentScale;
    let mRoll = -ail * 2400 * hubMomentScale;

    // Dissymmetry of lift (mild flapback) balanced by MD500 T-tail horizontal stabilizer pitch stiffness
    mPitch += vForward * 2.8;
    if (!this.onGround && vForward > 2.0) {
      const fwdWorld = quatRotate(this.quaternion, [0, 0, -1]);
      const pitchRad = Math.asin(clamp(fwdWorld[1], -1, 1));
      const qDyn = 0.5 * rho * vForward * vForward;
      mPitch -= pitchRad * Math.min(2400, qDyn * 1.25);
    }

    // Parasitic fuselage drag in body frame
    const speedMag = Math.hypot(vRight, vUp, vForward);
    const fDragX = -0.5 * rho * s.dragAreaSideM2 * speedMag * vRight;
    const fDragY = -0.5 * rho * s.dragAreaVerticalM2 * speedMag * vUp;
    const fDragZ = 0.5 * rho * s.dragAreaFrontM2 * speedMag * vForward;

    // Anti-torque tail rotor (CCW main rotor -> engine reaction yaw torque is NEGATIVE / nose right).
    // When freewheeling clutch disengages (engine off), only minor transmission bearing drag remains.
    const mainReactionYaw = this.engineOn
      ? -engineTorqueNm
      : -Math.min(180, rotorTorqueNm * 0.12);
    const hasTailRotor = !this.tailRotorFailed;
    const trimPedal = (this.yawAssist && hasTailRotor)
      ? clamp(-mainReactionYaw / (s.tailRotorArmM * 2600), -0.85, 0.85)
      : 0;
    const pedal = hasTailRotor ? clamp(rawRudder - trimPedal, -1, 1) : 0;
    this.pedalInput = pedal;
    const tailThrustAuthority = hasTailRotor ? 2600 * (this.rotorOmega / this.omegaNominal) ** 2 : 0;
    const tailForceX = pedal * tailThrustAuthority;
    const tailYawMoment = -tailForceX * s.tailRotorArmM;
    const weathercockYaw = -vRight * Math.max(0, vForward) * 32.0;
    const mYaw = mainReactionYaw + tailYawMoment + weathercockYaw;

    // Angular rate damping (aerodynamic rotor flapping + optional real-world SAS).
    // Smoothly relax pitch/roll damping only while skids are actively snagging on rough
    // terrain so real contact torques are not artificially swallowed while normal paved
    // liftoffs remain bit-for-bit stable.
    const [wx, wy, wz] = this.angularVelocity;
    const onGroundDampScale = 1.0 - 0.45 * clamp(this.skidSnagIntensity, 0, 1);
    const dampPitch = (this.sasEnabled ? 5200 : 2800) * onGroundDampScale;
    const dampRoll = (this.sasEnabled ? 4600 : 2400) * onGroundDampScale;
    const dampYaw = this.sasEnabled ? 5400 : 2400;

    let bodyFx = fRotorX + fDragX + tailForceX;
    let bodyFy = fRotorY + fDragY;
    let bodyFz = fRotorZ + fDragZ;
    let bodyMx = mPitch - wx * dampPitch;
    let bodyMy = mYaw - wy * dampYaw;
    let bodyMz = mRoll - wz * dampRoll;

    const worldF = quatRotate(this.quaternion, [bodyFx, bodyFy, bodyFz]);
    worldF[1] -= s.massKg * G;

    // 4-point skid landing gear spring-damper, surface-dependent friction & snagging
    const corners = [
      [-s.skidHalfTrackX, s.skidBottomY, s.skidFrontZ],
      [s.skidHalfTrackX, s.skidBottomY, s.skidFrontZ],
      [-s.skidHalfTrackX, s.skidBottomY, s.skidRearZ],
      [s.skidHalfTrackX, s.skidBottomY, s.skidRearZ],
    ];
    let groundContacts = 0;
    let groundFx = 0;
    let groundFy = 0;
    let groundFz = 0;
    let maxSnagIntensity = 0;
    let allContactsOnRunway = true;
    let hadSkidContact = false;
    const wWorld = quatRotate(this.quaternion, this.angularVelocity);
    const shearK = 16000; // N/m per corner tangential stiction stiffness
    const shearC = 2200;  // N·s/m per corner tangential damping (stable at dt=0.02s for Ixx=1100)
    const resolveSurface = (x, z) => {
      if (typeof surfaceAt !== 'function') return { onRunway: true, mu: 0.65, roughness: 0 };
      const raw = surfaceAt(x, z);
      if (typeof raw === 'boolean') {
        return raw
          ? { onRunway: true, mu: 0.58, roughness: 0 }
          : { onRunway: false, mu: 0.85, roughness: 1.0 };
      }
      if (raw && typeof raw === 'object') {
        const onRunway = raw.onRunway !== false;
        return {
          onRunway,
          mu: Number.isFinite(raw.mu) ? raw.mu : (onRunway ? 0.58 : 0.85),
          roughness: Number.isFinite(raw.roughness) ? clamp(raw.roughness, 0, 1.5) : (onRunway ? 0 : 1.0),
        };
      }
      return { onRunway: true, mu: 0.65, roughness: 0 };
    };
    for (let i = 0; i < corners.length; i++) {
      const c = corners[i];
      const shear = this._skidShear[i];
      const rWorld = quatRotate(this.quaternion, c);
      const px = this.position[0] + rWorld[0];
      const py = this.position[1] + rWorld[1];
      const pz = this.position[2] + rWorld[2];
      const gY = groundHeightAt(px, pz);
      const pen = gY - py;
      if (pen > 0) {
        groundContacts++;
        hadSkidContact = true;
        const surf = resolveSurface(px, pz);
        if (!surf.onRunway) allContactsOnRunway = false;
        const vx = this.velocity[0] + (wWorld[1] * rWorld[2] - wWorld[2] * rWorld[1]);
        const vy = this.velocity[1] + (wWorld[2] * rWorld[0] - wWorld[0] * rWorld[2]);
        const vz = this.velocity[2] + (wWorld[0] * rWorld[1] - wWorld[1] * rWorld[0]);
        const fn = Math.max(0, pen * s.skidSpringK - vy * s.skidDamperC);
        const vHoriz = Math.hypot(vx, vz);
        let muEff = surf.mu;
        if (surf.roughness > 0 && vHoriz > 1.5) {
          // Deterministic micro-roughness snagging: fast skids on unpaved terrain dig in,
          // creating continuous nose-over / dynamic rollover torques around the skid contact.
          const speedFactor = clamp((vHoriz - 1.5) / 8.0, 0, 1);
          const wave = Math.sin(px * 1.13 + pz * 0.71) * Math.cos(pz * 1.37 - px * 0.53);
          const snagPulse = clamp(0.45 + 0.55 * wave, 0, 1);
          const snag = clamp(surf.roughness * speedFactor * snagPulse, 0, 1.25);
          muEff += snag * 0.72;
          if (snag > maxSnagIntensity) maxSnagIntensity = snag;
        }
        shear[0] += vx * h;
        shear[1] += vz * h;
        let fx = -shearK * shear[0] - shearC * vx;
        let fz = -shearK * shear[1] - shearC * vz;
        const fMag = Math.hypot(fx, fz);
        const fMax = muEff * fn;
        if (fMag > fMax && fMag > 0) {
          const scale = fMax / fMag;
          fx *= scale;
          fz *= scale;
          // Slip the contact patch smoothly to match the clamped friction force
          shear[0] = clamp((-fx - shearC * vx) / shearK, -0.05, 0.05);
          shear[1] = clamp((-fz - shearC * vz) / shearK, -0.05, 0.05);
        }
        worldF[0] += fx;
        worldF[1] += fn;
        worldF[2] += fz;
        groundFx += fx;
        groundFy += fn;
        groundFz += fz;
        const tw = [
          rWorld[1] * fz - rWorld[2] * fn,
          rWorld[2] * fx - rWorld[0] * fz,
          rWorld[0] * fn - rWorld[1] * fx,
        ];
        const tb = quatInvRotate(this.quaternion, tw);
        bodyMx += tb[0];
        bodyMy += tb[1];
        bodyMz += tb[2];
      } else {
        shear[0] = 0;
        shear[1] = 0;
      }
    }

    // Airframe hull spring-damper contacts (roof/mast, shoulders, nose, belly, tail boom)
    const bodyMu = 0.85;
    const bodyK = s.airframeSpringK ?? s.skidSpringK * 0.75;
    const bodyC = s.airframeDamperC ?? s.skidDamperC * 0.85;
    const bodyShearK = 12000;
    const bodyShearC = 2400;
    const maxBodyFn = s.massKg * G * 2.5;
    for (let i = 0; i < this._airframeContacts.length; i++) {
      const c = this._airframeContacts[i];
      const shear = this._airframeShear[i];
      const rWorld = quatRotate(this.quaternion, c);
      const px = this.position[0] + rWorld[0];
      const py = this.position[1] + rWorld[1];
      const pz = this.position[2] + rWorld[2];
      const gY = groundHeightAt(px, pz);
      const pen = gY - py;
      if (pen > 0) {
        groundContacts++;
        const vx = this.velocity[0] + (wWorld[1] * rWorld[2] - wWorld[2] * rWorld[1]);
        const vy = this.velocity[1] + (wWorld[2] * rWorld[0] - wWorld[0] * rWorld[2]);
        const vz = this.velocity[2] + (wWorld[0] * rWorld[1] - wWorld[1] * rWorld[0]);
        const fn = clamp(pen * bodyK - vy * bodyC, 0, maxBodyFn);
        shear[0] += vx * h;
        shear[1] += vz * h;
        let fx = -bodyShearK * shear[0] - bodyShearC * vx;
        let fz = -bodyShearK * shear[1] - bodyShearC * vz;
        const fMag = Math.hypot(fx, fz);
        const fMax = bodyMu * fn;
        if (fMag > fMax && fMag > 0) {
          const scale = fMax / fMag;
          fx *= scale;
          fz *= scale;
          shear[0] = clamp((-fx - bodyShearC * vx) / bodyShearK, -0.05, 0.05);
          shear[1] = clamp((-fz - bodyShearC * vz) / bodyShearK, -0.05, 0.05);
        }
        worldF[0] += fx;
        worldF[1] += fn;
        worldF[2] += fz;
        groundFx += fx;
        groundFy += fn;
        groundFz += fz;
        const tw = [
          rWorld[1] * fz - rWorld[2] * fn,
          rWorld[2] * fx - rWorld[0] * fz,
          rWorld[0] * fn - rWorld[1] * fx,
        ];
        const tb = quatInvRotate(this.quaternion, tw);
        bodyMx += tb[0];
        bodyMy += tb[1];
        bodyMz += tb[2];
      } else {
        shear[0] = 0;
        shear[1] = 0;
      }
    }
    this.onGround = groundContacts > 0;
    this.groundForceWorld = [groundFx, groundFy, groundFz];
    this.groundLoadG = Math.hypot(groundFx, groundFy, groundFz) / (s.massKg * G);
    this.skidSnagIntensity = maxSnagIntensity;
    this.surfaceOnRunway = hadSkidContact ? allContactsOnRunway : true;

    // CG body-normal specific force (g), 8 Hz low-pass filtered to remove raw
    // 120 Hz spring-damper contact impulses and match reported G-load semantics.
    const nonGravX = worldF[0];
    const nonGravY = worldF[1] + s.massKg * G;
    const nonGravZ = worldF[2];
    const bodyUpWorld = quatRotate(this.quaternion, [0, 1, 0]);
    const rawSpecificForceG = (
      nonGravX * bodyUpWorld[0] + nonGravY * bodyUpWorld[1] + nonGravZ * bodyUpWorld[2]
    ) / (s.massKg * G);
    if (Number.isFinite(rawSpecificForceG)) {
      const lpfTau = 1 / (2 * Math.PI * 8); // 8 Hz cutoff
      const alpha = 1 - Math.exp(-h / lpfTau);
      this.specificForceG = this.specificForceG + (rawSpecificForceG - this.specificForceG) * alpha;
    }

    this.velocity[0] += (worldF[0] / s.massKg) * h;
    this.velocity[1] += (worldF[1] / s.massKg) * h;
    this.velocity[2] += (worldF[2] / s.massKg) * h;
    this.position[0] += this.velocity[0] * h;
    this.position[1] += this.velocity[1] * h;
    this.position[2] += this.velocity[2] * h;

    // Exact rigid-body Euler equations: I * w_dot = M - w x (I * w)
    const gyroX = (s.izz - s.iyy) * wy * wz;
    const gyroY = (s.ixx - s.izz) * wz * wx;
    const gyroZ = (s.iyy - s.ixx) * wx * wy;
    this.angularVelocity[0] = clamp(wx + ((bodyMx - gyroX) / s.ixx) * h, -2.5, 2.5);
    this.angularVelocity[1] = clamp(wy + ((bodyMy - gyroY) / s.iyy) * h, -2.5, 2.5);
    this.angularVelocity[2] = clamp(wz + ((bodyMz - gyroZ) / s.izz) * h, -2.5, 2.5);

    const [nwx, nwy, nwz] = this.angularVelocity;
    const dq = [nwx * 0.5 * h, nwy * 0.5 * h, nwz * 0.5 * h, 1];
    this.quaternion = quatNormalize(quatMul(this.quaternion, dq));

    // Anti-tunneling positional floor: prevents high-energy crashes, inverted drops,
    // or steep terrain steps from pushing the CG or airframe below ground surface.
    const cgGroundY = groundHeightAt(this.position[0], this.position[2]);
    let maxPen = cgGroundY + 0.35 - this.position[1];
    const projTolerance = 0.25;
    for (let i = 0; i < this._airframeContacts.length; i++) {
      const rWorld = quatRotate(this.quaternion, this._airframeContacts[i]);
      const gY = groundHeightAt(this.position[0] + rWorld[0], this.position[2] + rWorld[2]);
      const pen = gY - (this.position[1] + rWorld[1]);
      if (pen > projTolerance) maxPen = Math.max(maxPen, pen - projTolerance);
    }
    for (let i = 0; i < corners.length; i++) {
      const rWorld = quatRotate(this.quaternion, corners[i]);
      const gY = groundHeightAt(this.position[0] + rWorld[0], this.position[2] + rWorld[2]);
      const pen = gY - (this.position[1] + rWorld[1]);
      if (pen > projTolerance) maxPen = Math.max(maxPen, pen - projTolerance);
    }
    if (maxPen > 0) {
      this.position[1] += maxPen;
      if (this.velocity[1] < 0) this.velocity[1] *= 0.2;
      this.onGround = true;
    }

    if (this.onGround && !this._prevOnGround) {
      this.touchdownSinkRate = Math.max(0, -this._prevVsi);
    } else if (!this.onGround) {
      this.touchdownSinkRate = null;
    }

    this.ias = Math.hypot(this.velocity[0], this.velocity[2]);
    this.vsi = this.velocity[1];
    this._prevOnGround = this.onGround;
    this._prevVsi = this.vsi;
    this.agl = Math.max(0, this.position[1] + s.skidBottomY - groundHeightAt(this.position[0], this.position[2]));

    return this.getTelemetry();
  }

  getTelemetry() {
    const s = this.specs;
    return {
      position: [...this.position],
      velocity: [...this.velocity],
      quaternion: [...this.quaternion],
      angularVelocity: [...this.angularVelocity],
      rotorRpmPct: (this.rotorOmega / this.omegaNominal) * 100,
      torquePct: this.torquePct,
      thrustN: this.thrustN,
      inducedVelocity: this.inducedVelocity,
      groundEffect: this.groundEffect,
      mainRotorAngle: this.mainRotorAngle,
      tailRotorAngle: this.tailRotorAngle,
      ias: this.ias,
      vsi: this.vsi,
      agl: this.agl,
      onGround: this.onGround,
      engineOn: this.engineOn,
      tailRotorFailed: Boolean(this.tailRotorFailed),
      trimPitch: this.trimPitch,
      trimRoll: this.trimRoll,
      specificForceG: this.specificForceG,
      groundLoadG: this.groundLoadG,
      groundForceN: [...this.groundForceWorld],
      touchdownSinkRate: this.touchdownSinkRate,
      skidSnagIntensity: this.skidSnagIntensity,
      surfaceOnRunway: this.surfaceOnRunway,
      hoverCollectiveEst: this.hoverCollectiveEstimate(this.position[1], this.agl + s.rotorMastHeightM),
    };
  }
}
