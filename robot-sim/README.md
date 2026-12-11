# Pick-and-place robot cell

A physics simulation of a six-axis robot arm picking up boxes and stacking
them, running entirely in the browser. Every joint's motor torque (or force)
and speed is shown live, both in the 3D view and in a telemetry panel.

## Run it

No install or build step. From the repository root:

```bash
python3 -m http.server 8000
```

Then open <http://localhost:8000/robot-sim/>. It has to be served like this;
opening `index.html` straight from disk will not load the physics engine.

## What you see

- **3D view.** Drag to orbit, scroll to zoom. An orange arc around each joint
  shows its motor torque and a blue arc its speed; a full sweep means the
  torque limit or the top of the speed scale, and the arrowhead shows
  direction. The two gripper fingers slide, so they get straight arrows.
  Green arrows are the contact forces acting on the boxes.
- **Telemetry panel.** One row per joint with the current torque/force and
  speed plus a chart of the last 8 seconds. Point at any chart to read all
  joints at that moment in the past.
- **Controls.** Pause, single-step, reset, run at ¼× to 2× speed, make the
  boxes up to five times heavier (watch the shoulder torque climb), and switch
  each overlay on or off. Space bar pauses.

## How it works

- **Physics: [MuJoCo](https://mujoco.org/)**, Google DeepMind's robotics
  physics engine, compiled to WebAssembly (the official `@mujoco/mujoco`
  build). It simulates the arm's rigid-body dynamics, the motors, and the
  friction contacts between fingers, boxes and tables at 500 steps per second.
  Nothing is scripted or faked: boxes are held only by finger friction, and
  will slip or be dropped if the physics says so.
- **Robot.** A generic six-axis arm (about 0.8 m reach) with a parallel-jaw
  gripper, described in `src/model.js`. Motor torque limits are 150 N·m for
  the three big joints and 28 N·m for the wrist; grip force is limited to
  40 N per finger.
- **Control.** A small state machine (`src/sim.js`) plans a path for the tool,
  converts it to joint angles with damped-least-squares inverse kinematics,
  and feeds the targets to a PD servo on each joint with gravity
  compensation. The torque shown is the total the motor delivers.
- **Rendering: [three.js](https://threejs.org/)**, drawing whatever shapes are
  in the physics model.

### Why not Unity?

Unity can export to the web, but building a Unity project needs the Unity
editor and a licence, and the result is a large opaque bundle. MuJoCo in
WebAssembly needs no build step, is designed for robot arms (it reports joint
torques and contact forces directly) and stays a few plain files anyone can
read and change.

## Files

- `index.html`, `style.css`: the page
- `src/model.js`: the robot, tables and boxes (MuJoCo's XML format)
- `src/sim.js`: physics stepping and the pick-and-place controller
- `src/view.js`: 3D scene and the force/speed overlays
- `src/panel.js`: telemetry panel and charts
- `src/main.js`: main loop and controls
- `vendor/`: MuJoCo and three.js, copied in (see `vendor/README.md`)
- `test/pick.test.mjs`: headless tests of the physics and controller

## Tests

The physics and controller run without a browser:

```bash
node --test robot-sim/test/*.test.mjs
```

This runs full pick-and-place cycles from several starting layouts, with
heavier boxes, and back to back, and checks every box ends up in its slot
with no motor exceeding its limit.
