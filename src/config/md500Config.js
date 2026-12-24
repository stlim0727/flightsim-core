import { MD500_SPECS } from '../physics/HelicopterPhysics.js';

/**
 * Shared aircraft configuration & structural spec for the MD 500 helicopter.
 * Physical rotor/mass parameters are sourced from MD500_SPECS so physics,
 * collision/skid contact, and rendering share one source of truth.
 */
export const MD500_CONFIG = Object.freeze({
  id: 'MD500',
  name: 'MD 500',
  shortName: 'MD 500',
  isHelicopter: true,
  specs: Object.freeze({
    type: 'helicopter',
    category: 'light-utility',
    cruiseSpeedKts: 135,
    maxSpeedKts: 152,
    serviceCeilingFt: 16000,
    rangeNm: 230,
    wingSpanM: MD500_SPECS.rotorRadiusM * 2,
    lengthM: 9.4,
    heightM: 2.86,
  }),
  massProperties: Object.freeze({
    emptyMassKg: 672,
    maxTakeoffMassKg: 1361,
    currentMassKg: MD500_SPECS.massKg,
    fuelCapacityKg: 195,
    wingAreaM2: Math.PI * MD500_SPECS.rotorRadiusM ** 2,
  }),
  aerodynamics: Object.freeze({
    wingAreaM2: Math.PI * MD500_SPECS.rotorRadiusM ** 2,
    aspectRatio: 12,
    oswaldEfficiency: 0.85,
  }),
  speeds: Object.freeze({
    vRotate: 0,
    vApproach: 55,
    vCruise: 135,
    vNe: 152,
    vStallClean: 0,
    vStallLanding: 0,
  }),
  landingGear: Object.freeze({
    retractable: false,
    contacts: Object.freeze({
      skidFrontLeft: Object.freeze([-MD500_SPECS.skidHalfTrackX, MD500_SPECS.skidBottomY, MD500_SPECS.skidFrontZ]),
      skidFrontRight: Object.freeze([MD500_SPECS.skidHalfTrackX, MD500_SPECS.skidBottomY, MD500_SPECS.skidFrontZ]),
      skidRearLeft: Object.freeze([-MD500_SPECS.skidHalfTrackX, MD500_SPECS.skidBottomY, MD500_SPECS.skidRearZ]),
      skidRearRight: Object.freeze([MD500_SPECS.skidHalfTrackX, MD500_SPECS.skidBottomY, MD500_SPECS.skidRearZ]),
    }),
    contactHeightM: -MD500_SPECS.skidBottomY,
    skidHeightM: -MD500_SPECS.skidBottomY,
    maxRunwaySlopeDeg: 10,
  }),
  camera: Object.freeze({
    cockpitOffset: Object.freeze([0.32, 0.25, -0.78]),
    chaseDistance: 13.5,
    chaseHeight: 3.8,
  }),
  dimensions: Object.freeze({
    wingspanM: MD500_SPECS.rotorRadiusM * 2,
    lengthM: 9.4,
    heightM: 2.86,
  }),
  audio: Object.freeze({
    engineType: 'turboshaft',
    rotorBlades: MD500_SPECS.rotorBlades,
    nominalRpm: MD500_SPECS.rotorNominalRpm,
  }),
  envelope: Object.freeze({
    maxClimbRateFpm: 1700,
    minRunwayM: 15,
    canHover: true,
    vtol: true,
  }),
  runwayRequirements: Object.freeze({
    minLengthM: 15,
    allowUnpaved: true,
    allowMilitary: true,
    allowHelipad: true,
  }),
});

export const MD500_AIRCRAFT_SPEC = Object.freeze({
  id: 'MD500',
  type: 'helicopter',
  name: 'MD 500',
  massKg: MD500_SPECS.massKg,
  cruiseKts: 135,
  maxKts: 152,
  ceilingFt: 16000,
  minRunwayM: 15,
  limitLoad: Object.freeze({ min: -0.5, max: 3.5 }),
  ultimateLoad: Object.freeze({ min: -0.75, max: 5.25 }),
  hardLandingGThreshold: 1.8,
  crashGThreshold: 3.2,
  vtol: true,
});
