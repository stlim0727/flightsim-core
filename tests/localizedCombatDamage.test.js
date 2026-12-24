import test from 'node:test';
import assert from 'node:assert/strict';
import {
  classifyLocalizedHit,
  createLocalizedDamage,
  applyLocalizedHit,
  advanceWingLoss,
  localizedFireDamage,
  localizedFlightEffects,
  damageRoll,
} from '../src/physics/localizedCombatDamage.js';

test('classifies body-space hits into aircraft zones', () => {
  assert.equal(classifyLocalizedHit({ x: -2, y: 0, z: 0 }), 'wingL');
  assert.equal(classifyLocalizedHit({ x: 2, y: 0, z: 0 }), 'wingR');
  assert.equal(classifyLocalizedHit({ x: 0, y: 0, z: -2 }), 'engine');
  assert.equal(classifyLocalizedHit({ x: 0, y: 0, z: 2 }), 'tail');
  assert.equal(classifyLocalizedHit({ x: 0, y: 0.5, z: 0 }), 'cockpit');
  assert.equal(classifyLocalizedHit({ x: 0, y: 0, z: 0 }), 'fuselage');
});

test('tracks localized damage, wing loss timer, fire, and flight effects', () => {
  const state = createLocalizedDamage({ damageMultiplier: 1, fuelFireChance: 1 });
  assert.ok(state);
  const res = applyLocalizedHit(state, 'wingL', 0.9, 0.5, { player: true });
  assert.equal(res.injured, false);
  assert.ok(state.wingLossSeconds !== null);
  assert.equal(advanceWingLoss(state, 0.2), false);
  assert.equal(advanceWingLoss(state, 0.5), true);

  applyLocalizedHit(state, 'fuselage', 0.1, 0.1, { source: 'cannon' });
  assert.equal(state.burning, true);
  assert.ok(localizedFireDamage(state, 2) > 0);

  const fx = localizedFlightEffects(state);
  assert.equal(fx.rollAuthority, 0);
  assert.ok(fx.rollBias > 0);
  assert.ok(damageRoll(42, 0) >= 0 && damageRoll(42, 0) < 1);
});
