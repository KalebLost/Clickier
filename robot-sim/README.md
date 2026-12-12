# Belt-picking robot cell

A physics simulation of a six-axis robot arm taking boxes off a moving
conveyor belt and stacking them, running entirely in the browser. The robot
finds the boxes with a depth camera on its gripper. The camera's pictures
arrive late, so the robot runs a prediction model that works out where each
box has got to by now; you can change the belt speed and the delay, and
switch the prediction off to see what it is worth. Every joint's motor torque
(or force) and speed is shown live, both in the 3D view and in a telemetry
panel.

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
- **Gripper camera.** The inset at the top right is the picture the robot is
  working from, in colour or as the depth image, and how old it is. It is
  the newest picture the robot has *received*, so it lags the main view by
  the picture delay. A thin outline marks each box as that picture shows it;
  the bold outline with a cross is where the robot is aiming right now. With
  prediction on, the bold outline runs ahead of the pictured box by the
  distance the belt has carried it since. The same two outlines are drawn on
  the belt in the main view, where the thin one visibly trails the real box.
- **Grasp attempts.** A log of each attempt: belt speed, picture delay,
  whether the robot aimed with the prediction or at the last picture, how far
  the gripper was from the box's true centre when the jaws closed, and
  whether it got the box.
- **Telemetry panel.** One row per joint with the current torque/force and
  speed plus a chart of the last 8 seconds. Point at any chart to read all
  joints at that moment in the past.
- **Controls.** Belt speed (0.05 to 0.30 m/s), picture delay (0 to 500 ms)
  and what the robot aims at (predicted position or last picture). Also
  pause, single-step, reset, playback at ¼× to 2×, box mass up to ×5 (watch
  the shoulder torque climb), and switches for each overlay and the camera
  view. Space bar pauses.

### Things to try

1. Leave prediction on and drag the belt speed from 0.05 to 0.30 m/s, or the
   delay up to 500 ms. The aim error stays around a millimetre and every box
   is caught.
2. Set the belt to 0.20 m/s and switch to "Last picture". The gripper now
   comes down where the box was a moment ago; the log shows errors of several
   centimetres and misses. Missed boxes drop into the bin at the end of the
   belt and come round again.
3. With "Last picture" still on, slow the belt to 0.05 m/s and shorten the
   delay. The robot catches boxes again, off-centre: without prediction the
   error is roughly belt speed × (picture delay + the time the camera cannot
   see the box during the final approach).

## How it works

- **Physics: [MuJoCo](https://mujoco.org/)**, Google DeepMind's robotics
  physics engine, compiled to WebAssembly (the official `@mujoco/mujoco`
  build). It simulates the arm's rigid-body dynamics, the motors, and the
  friction contacts between fingers, boxes, belt and table at 1000 steps per second.
  Nothing is scripted or faked: boxes are held only by finger friction, and
  will slip or be dropped if the physics says so.
- **Robot.** A generic six-axis arm (about 0.8 m reach) with a parallel-jaw
  gripper, described in `src/model.js`. Motor torque limits are 150 N·m for
  the three big joints and 28 N·m for the wrist; grip force is limited to
  40 N per finger.
- **The belt.** A conveyor 0.3 m wide carries boxes past the robot. It uses
  MuJoCo's moving-surface contact (`surfacevel`), so boxes are carried along
  by friction. A feeder releases one box at a time from a tunnel when the
  robot is free; boxes the robot does not take fall into a bin at the far end
  and are fed again.
- **Seeing.** A depth camera (160 × 120 pixels) is mounted beside the
  gripper, tilted in to look just below the fingertips. It is simulated by
  casting one ray per pixel into the physics world, with noise of about a
  millimetre added. `src/perception.js` works only from that depth image:
  it turns pixels into 3D points, keeps those standing above the belt,
  groups them into objects and fits a rectangle to each object's top face,
  which gives the box's position, angle and size. The robot's controller
  never reads a box's true position from the physics.
- **Picture delay.** The camera takes ten pictures a second. Each one is
  held back for the picture delay before the robot gets it, stamped with the
  time it was taken, the way a real camera's exposure, transfer and image
  processing add latency.
- **Prediction model** (`src/tracker.js`). For every box it has seen, the
  robot keeps a position and a velocity, corrected by each new picture: a
  constant-velocity Kalman filter, one per box. Close-up pictures count for
  more than distant ones, and a measurement far from what was expected makes
  the filter relearn the speed (so it follows a belt speed change). Where the
  box is now is then position + velocity × time since that picture was
  taken. The robot never needs to be told the belt speed; the panel shows
  the speed it has measured.
- **Control.** A small state machine (`src/sim.js`) parks the gripper camera
  looking up the belt. Once a box has been seen in three pictures and can be
  reached in time, the arm swings over to meet it, rides along above it for
  a few close-up pictures, descends, grips and lifts while still moving with
  it, then stacks it. For the last part of the descent the camera is too
  close to see the box, so the model alone says where it is. The robot knows
  it is holding something because the jaws stop before closing fully. Tool
  paths are converted to joint angles with damped-least-squares inverse
  kinematics and fed to a PD servo on each joint with gravity compensation.
  The torque shown is the total the motor delivers.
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
- `src/model.js`: the robot, belt, table and boxes (MuJoCo's XML format)
- `src/sim.js`: physics stepping, the belt feeder, the delayed camera feed and
  the robot's controller
- `src/perception.js`: the gripper's depth camera and box detection
- `src/tracker.js`: the prediction model
- `src/view.js`: 3D scene, the force/speed overlays and the camera view
- `src/panel.js`: telemetry panel and charts
- `src/main.js`: main loop and controls
- `vendor/`: MuJoCo and three.js, copied in (see `vendor/README.md`)
- `test/`: headless tests of the physics, the tracker and the controller

## Tests

The physics and controller run without a browser:

```bash
node --test robot-sim/test/*.test.mjs
```

This runs full cycles at belt speeds from 0.08 to 0.30 m/s, with pictures
half a second old, with the belt speed changed in the middle of a pick, with
heavier boxes, and back to back, and checks every box ends up stacked in a
slot with no misses and no motor near its limit. It also checks the tracker
on its own, that pictures arrive late by the set delay, that the measured
belt speed matches the real one, and that with prediction switched off the
robot misses on a fast belt.
