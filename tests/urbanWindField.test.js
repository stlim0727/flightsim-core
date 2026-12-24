import test from 'node:test';
import assert from 'node:assert/strict';
import { UrbanWindField } from '../src/physics/UrbanWindField.js';

test('shelters mean wind downwind of a synthetic building', () => {
  const field = new UrbanWindField({
    profile: 'calm-debug-v1',
    meanFromDeg: 0, // blowing from north toward +Z south
    meanSpeed: 10,
    referenceHeight: 100,
    streetY: 0,
    waterY: 0,
    obstacles: [{ x: 0, z: 0, w: 40, d: 40, h: 100, rot: 0 }],
  });
  const open = { x: 0, y: 0, z: 0 };
  const wake = { x: 0, y: 0, z: 0 };
  field.sample({ x: 300, y: 50, z: 60 }, 0, open);
  field.sample({ x: 0, y: 50, z: 60 }, 0, wake);
  const openSpeed = Math.hypot(open.x, open.z);
  const wakeSpeed = Math.hypot(wake.x, wake.z);
  assert.ok(openSpeed > 5, `expected open wind > 5 m/s, got ${openSpeed}`);
  assert.ok(wakeSpeed < openSpeed, `expected wake (${wakeSpeed}) slower than open (${openSpeed})`);
});
