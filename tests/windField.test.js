import test from 'node:test';
import assert from 'node:assert/strict';
import { WindField, WIND_PROFILES } from '../src/physics/WindField.js';

test('calm profile produces zero wind anywhere', () => {
  const wind = new WindField({ profile: 'calm-debug-v1', seed: 123 });
  const out = { x: 0, y: 0, z: 0 };
  wind.sample({ x: 100, y: 50, z: -200 }, 12.5, out);
  assert.deepEqual(out, { x: 0, y: 0, z: 0 });
});

test('sampling is deterministic and order-independent', () => {
  assert.ok(WIND_PROFILES['incheon-crosswind-v1']);
  const wind = new WindField({ profile: 'incheon-crosswind-v1', seed: 'abc', runwayHeadingDeg: 340 });
  const a = { x: 0, y: 0, z: 0 };
  const b = { x: 0, y: 0, z: 0 };
  wind.sample({ x: 50, y: 120, z: -300 }, 4.2, a);
  wind.sample({ x: 999, y: 10, z: 999 }, 99.0, b);
  wind.sample({ x: 50, y: 120, z: -300 }, 4.2, b);
  assert.deepEqual(a, b);
});

test('rejects invalid profiles and scales', () => {
  assert.throws(() => new WindField({ profile: 'nonexistent' }), RangeError);
  assert.throws(() => new WindField({ spatialScale: 0 }), RangeError);
});
