// Headless check of the physics, the gripper camera and the controller: run a
// full cycle and make sure every box ends up in its slot. Run with:  node --test robot-sim/test/*.test.mjs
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

// The robot chooses the order itself from what its camera sees, so check the
// result rather than which box went where: every slot holds two boxes, one
// resting on the table and one resting on top of it.
function assertStacked(sim) {
  const stacks = PLACE_SLOTS.map(() => []);
  for (const box of sim.boxes) {
    const p = sim.boxPose(box);
    const slot = PLACE_SLOTS.findIndex(([sx, sy]) => Math.hypot(p.pos[0] - sx, p.pos[1] - sy) < 0.015);
    assert.ok(slot >= 0, `${box.name} is not in a slot (it is at ${p.pos.map((v) => v.toFixed(3))})`);
    stacks[slot].push(p);
  }
  stacks.forEach((stack, i) => {
    assert.equal(stack.length, 2, `slot ${i + 1} should hold two boxes`);
    const [lower, upper] = stack.sort((a, b) => a.pos[2] - b.pos[2]);
    assert.ok(Math.abs(lower.bottom - TABLE_TOP) < 0.003, `slot ${i + 1}: lower box is not on the table`);
    assert.ok(Math.abs(upper.bottom - lower.top) < 0.003, `slot ${i + 1}: upper box is not resting on the lower one`);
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

test('the first scan finds every box to within a few millimetres', async () => {
  const sim = await Sim.create({ seed: 21 });
  while (!sim.lastLook) sim.step();
  const { found } = sim.lastLook;
  assert.equal(found.length, sim.boxes.length);
  for (const box of sim.boxes) {
    const p = sim.boxPose(box);
    const det = found.find((d) => Math.hypot(d.x - p.pos[0], d.y - p.pos[1]) < 0.005);
    assert.ok(det, `${box.name} was not found within 5 mm of where it is`);
    const [long, short] = [...box.half.slice(0, 2)].sort((a, b) => b - a).map((h) => 2 * h);
    assert.ok(Math.abs(det.length - long) < 0.008 && Math.abs(det.width - short) < 0.008,
      `${box.name} measured ${det.length.toFixed(3)} x ${det.width.toFixed(3)}, is ${long} x ${short}`);
    assert.ok(Math.abs(det.height - 2 * box.half[2]) < 0.004, `${box.name} height is off`);
  }
});

test('a box moved behind the robot\'s back is found again and still stacked', async () => {
  const sim = await Sim.create({ seed: 5 });
  while (sim.placed < 3) sim.step();
  // The smallest box is picked last. Slide it 9 cm, so the robot's earlier
  // estimate of where it is has gone stale.
  const small = sim.boxes[5];
  sim.data.qpos[small.qadr] -= 0.09;
  // Without the move there is one more scan (the final check that the table
  // is clear). Failing to find the box where expected should add another.
  let scans = 0, last = sim.phase;
  for (let i = 0; i < 90 / sim.dt && sim.phase !== 'Cycle complete'; i++) {
    sim.step();
    if (sim.phase !== last && sim.phase === 'Scanning the table') scans++;
    last = sim.phase;
  }
  assert.equal(sim.phase, 'Cycle complete');
  assert.ok(scans >= 2, `expected an extra scan of the table, saw ${scans}`);
  assertStacked(sim);
});
