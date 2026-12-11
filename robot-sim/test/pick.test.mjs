// Headless check of the physics and the controller: run a full cycle and make
// sure every box ends up in its slot. Run with:  node --test robot-sim/test/*.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { Sim } from '../src/sim.js';
import { PLACE_SLOTS, TABLE_TOP } from '../src/model.js';

function runCycle(sim, maxSeconds = 90) {
  const peak = sim.joints.map(() => 0);
  const steps = maxSeconds / sim.dt;
  for (let i = 0; i < steps && sim.phase !== 'Cycle complete'; i++) {
    sim.step();
    sim.joints.forEach((j, k) => { peak[k] = Math.max(peak[k], Math.abs(sim.jointState(j).tau)); });
  }
  return peak;
}

function assertStacked(sim) {
  sim.boxes.forEach((box, i) => {
    const [sx, sy] = PLACE_SLOTS[i % PLACE_SLOTS.length];
    const p = sim.boxPose(box);
    const off = Math.hypot(p.pos[0] - sx, p.pos[1] - sy);
    assert.ok(off < 0.015, `${box.name} is ${(off * 1000).toFixed(1)} mm from its slot`);
    if (i < PLACE_SLOTS.length) {
      assert.ok(Math.abs(p.bottom - TABLE_TOP) < 0.003, `${box.name} is not resting on the table`);
    } else {
      const below = sim.boxPose(sim.boxes[i - PLACE_SLOTS.length]);
      assert.ok(Math.abs(p.bottom - below.top) < 0.003, `${box.name} is not resting on the box below`);
    }
  });
}

for (const seed of [1, 2, 3, 4, 5]) {
  test(`stacks all six boxes (layout ${seed})`, async () => {
    const sim = await Sim.create({ seed });
    const peak = runCycle(sim);
    assert.equal(sim.phase, 'Cycle complete');
    assertStacked(sim);
    sim.joints.forEach((j, k) => {
      assert.ok(peak[k] <= j.limit + 1e-6, `${j.label} exceeded its limit: ${peak[k].toFixed(1)}`);
    });
  });
}

test('still stacks them when the boxes are five times heavier', async () => {
  const sim = await Sim.create({ seed: 7 });
  const light = runCycle(sim);
  sim.reset();
  sim.setMassScale(5);
  const heavy = runCycle(sim);
  assert.equal(sim.phase, 'Cycle complete');
  assertStacked(sim);
  const shoulder = sim.joints.findIndex((j) => j.name === 'j2');
  assert.ok(heavy[shoulder] > light[shoulder] + 10, 'heavier boxes should load the shoulder more');
});

test('a second cycle starts on its own and also completes', async () => {
  const sim = await Sim.create({ seed: 11 });
  runCycle(sim);
  while (sim.cycle === 0) sim.step();
  runCycle(sim);
  assert.equal(sim.phase, 'Cycle complete');
  assertStacked(sim);
});
