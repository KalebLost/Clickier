import assert from 'node:assert/strict';
import { PLACE_SLOTS, TABLE_TOP } from '../src/model.js';

/** Run until the cycle completes; returns each arm joint's peak torque. */
export function runCycle(sim, maxSeconds = 170) {
  const peak = sim.arm.map(() => 0);
  for (let n = maxSeconds / sim.dt; n > 0 && sim.phase !== 'Cycle complete'; n--) {
    sim.step();
    sim.arm.forEach((j, k) => { peak[k] = Math.max(peak[k], Math.abs(sim.jointState(j).tau)); });
  }
  return peak;
}

// Which box goes where depends on the order they come down the belt, so check
// the result rather than the assignment: every slot holds two boxes, one
// resting on the table and one resting on top of it.
export function assertStacked(sim) {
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
