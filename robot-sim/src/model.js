// The physical world, described in MuJoCo's MJCF format: a 6-axis arm with a
// parallel-jaw gripper on a pedestal, a conveyor belt that brings boxes past
// it and a destination table. Units are SI (metres, kilograms, seconds, newtons).

export const TABLE_TOP = 0.4; // height of the belt surface and the table top

// Arm joints, base to tool. `limit` is the motor's torque limit in N·m and
// `vmax` is only the scale used for drawing speed (rad/s).
export const ARM_JOINTS = [
  { name: 'j1', label: 'J1', title: 'Base yaw', limit: 150, vmax: 2.0 },
  { name: 'j2', label: 'J2', title: 'Shoulder', limit: 150, vmax: 2.0 },
  { name: 'j3', label: 'J3', title: 'Elbow', limit: 150, vmax: 2.0 },
  { name: 'j4', label: 'J4', title: 'Forearm roll', limit: 28, vmax: 3.0 },
  { name: 'j5', label: 'J5', title: 'Wrist pitch', limit: 28, vmax: 3.0 },
  { name: 'j6', label: 'J6', title: 'Tool roll', limit: 28, vmax: 3.0 },
];

// Gripper fingers slide rather than turn, so force is in N and speed in m/s.
export const FINGER_JOINTS = [
  { name: 'f1', label: 'G1', title: 'Finger left', limit: 40, vmax: 0.15 },
  { name: 'f2', label: 'G2', title: 'Finger right', limit: 40, vmax: 0.15 },
];

export const FINGER_MAX = 0.06; // how far each finger opens from the centre line

export const TCP_Z = 0.109; // tool point (between the fingertips), along the flange's z

// Depth camera on the gripper. It sits on a bracket beside the palm and is
// tilted inward so that it looks at the spot just below the fingertips.
export const CAMERA = {
  name: 'wrist_cam',
  pos: [0, 0.085, 0.045], // in the tool flange's frame (z points out of the tool)
  tilt: (25 * Math.PI) / 180, // toward the tool axis
  fovy: 58, // vertical field of view, degrees
  width: 160, height: 120, // depth image size in pixels
};

// Boxes: half-sizes in metres, mass in kg. Listed largest first so that the
// big ones end up at the bottom of the stack.
export const BOXES = [
  { name: 'box1', half: [0.060, 0.040, 0.035], mass: 1.5, color: '#c8553d' },
  { name: 'box2', half: [0.055, 0.040, 0.030], mass: 1.0, color: '#d9a441' },
  { name: 'box3', half: [0.050, 0.035, 0.035], mass: 0.8, color: '#5b8e7d' },
  { name: 'box4', half: [0.040, 0.030, 0.030], mass: 0.5, color: '#4f6d9a' },
  { name: 'box5', half: [0.035, 0.030, 0.030], mass: 0.3, color: '#8d6a9f' },
  { name: 'box6', half: [0.030, 0.025, 0.025], mass: 0.15, color: '#b7b7a4' },
];

// The conveyor belt runs along world y, carrying boxes in the +y direction
// from a feeder tunnel, past the robot, to a reject bin at the far end.
export const BELT = {
  x: 0.52, halfWidth: 0.15, // centre line and half the belt's width
  start: -1.2, end: 0.62, // y of the two ends
  feedY: -0.96, // where the feeder sets a box down (inside the tunnel)
  tunnelEnd: -0.88,
  speed: 0.15, minSpeed: 0.05, maxSpeed: 0.3, // m/s
};
// Boxes that are not on the belt wait out of sight inside the belt's base.
export const PARKING = [
  [0.45, -0.9], [0.59, -0.9], [0.45, -0.7], [0.59, -0.7], [0.45, -0.5], [0.59, -0.5],
];
// Where boxes are put down: a row of three, stacked two high.
export const PLACE_SLOTS = [
  [-0.17, 0.56], [0.0, 0.56], [0.17, 0.56],
];
export const PLACE_GRIP_YAW = Math.PI / 2; // fingers close along world y there

// The part of the world the camera searches for boxes: the open belt surface.
export const BELT_ROI = [BELT.x - 0.145, BELT.x + 0.145, BELT.tunnelEnd + 0.04, BELT.end - 0.01]; // xMin, xMax, yMin, yMax

function rgba(hex, a = 1) {
  const n = parseInt(hex.slice(1), 16);
  const c = [(n >> 16) & 255, (n >> 8) & 255, n & 255].map((v) => (v / 255).toFixed(3));
  return `${c.join(' ')} ${a}`;
}

export function buildModelXml() {
  const armJoint = (j, axis, range) =>
    `<joint name="${j.name}" class="arm" axis="${axis}" range="${range}" actuatorfrcrange="${-j.limit} ${j.limit}"/>`;
  const [j1, j2, j3, j4, j5, j6] = ARM_JOINTS;
  const [f1, f2] = FINGER_JOINTS;
  const look = [0, -Math.sin(CAMERA.tilt), Math.cos(CAMERA.tilt)]; // viewing direction
  const cam = CAMERA.pos.join(' ');
  const lens = CAMERA.pos.map((v, i) => v + 0.014 * look[i]).join(' ');

  const beltHalf = (BELT.end - BELT.start) / 2, beltMid = (BELT.end + BELT.start) / 2;
  const tunnelHalf = (BELT.tunnelEnd - BELT.start) / 2, tunnelMid = (BELT.tunnelEnd + BELT.start) / 2;

  const boxes = BOXES.map((b, i) => {
    const [cx, cy] = PARKING[i];
    return `
    <body name="${b.name}" pos="${cx} ${cy} ${b.half[2] + 0.002}">
      <freejoint name="${b.name}_free"/>
      <geom name="${b.name}_geom" class="box" type="box" size="${b.half.join(' ')}" mass="${b.mass}" rgba="${rgba(b.color)}"/>
    </body>`;
  }).join('');

  // Position servo + velocity servo per arm joint: together they form a PD
  // controller that tracks a moving target without lagging behind it.
  const big = { kp: 3000, kv: 300 };
  const small = { kp: 600, kv: 40 };
  const servo = (j, g) => `
    <position name="${j.name}_pos" joint="${j.name}" kp="${g.kp}"/>
    <velocity name="${j.name}_vel" joint="${j.name}" kv="${g.kv}"/>`;

  return `
<mujoco model="pick_and_place">
  <compiler angle="radian" autolimits="true"/>
  <!-- 1 ms steps: firm finger contacts chatter at 2 ms. implicitfast keeps
       the stiff joint servos stable; the elliptic friction cone with a high
       impratio stops gripped boxes creeping out of the jaws. -->
  <option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="10"/>

  <default>
    <geom friction="0.8 0.005 0.0001"/>
    <default class="arm">
      <joint armature="0.1" damping="2" actuatorgravcomp="true"/>
      <geom contype="0" conaffinity="1" rgba="0.82 0.84 0.87 1"/>
    </default>
    <default class="housing">
      <geom contype="0" conaffinity="1" type="cylinder" rgba="0.25 0.28 0.33 1"/>
    </default>
    <default class="finger">
      <joint type="slide" armature="0.02" damping="300" range="0 ${FINGER_MAX}"/>
      <!-- Firm, high-priority contact on the finger pads (the values DeepMind's
           own gripper models use). With softer contacts a gripped box creeps
           along the pads as the arm swings. Group 3 lets the camera ignore
           the robot's own fingers. -->
      <geom group="3" contype="0" conaffinity="1" type="box" friction="2.0 0.02 0.0001" condim="4"
            priority="1" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.16 0.17 0.2 1"/>
    </default>
    <default class="camera">
      <geom contype="0" conaffinity="0" rgba="0.1 0.11 0.13 1"/>
    </default>
    <default class="box">
      <geom condim="4" friction="0.9 0.01 0.0001"/>
    </default>
    <!-- Belt frame and tunnel: looks only, nothing collides with them. -->
    <default class="trim">
      <geom contype="0" conaffinity="0" rgba="0.36 0.38 0.42 1"/>
    </default>
    <default class="bin">
      <geom type="box" rgba="0.24 0.3 0.36 1"/>
    </default>
    <default class="scenery">
      <geom rgba="0.55 0.5 0.44 1"/>
    </default>
  </default>

  <worldbody>
    <geom name="floor" type="plane" size="3 3 0.1" rgba="0.2 0.22 0.25 1"/>
    <geom name="pedestal" class="scenery" type="cylinder" size="0.11 ${TABLE_TOP / 2}" pos="0 0 ${TABLE_TOP / 2}" rgba="0.3 0.32 0.36 1"/>
    <!-- Conveyor: surfacevel makes the top act as a moving surface, so
         friction carries along whatever rests on it. -->
    <geom name="belt" type="box" size="${BELT.halfWidth} ${beltHalf} 0.02" pos="${BELT.x} ${beltMid} ${TABLE_TOP - 0.02}"
          surfacevel="0 ${BELT.speed} 0" friction="1 0.005 0.0001" rgba="0.13 0.14 0.16 1"/>
    <geom class="trim" type="box" size="${BELT.halfWidth} ${beltHalf} ${(TABLE_TOP - 0.04) / 2}" pos="${BELT.x} ${beltMid} ${(TABLE_TOP - 0.04) / 2}" rgba="0.3 0.32 0.36 1"/>
    <geom class="trim" type="box" size="0.012 ${beltHalf + 0.02} 0.03" pos="${BELT.x - BELT.halfWidth - 0.012} ${beltMid} ${TABLE_TOP - 0.036}"/>
    <geom class="trim" type="box" size="0.012 ${beltHalf + 0.02} 0.03" pos="${BELT.x + BELT.halfWidth + 0.012} ${beltMid} ${TABLE_TOP - 0.036}"/>
    <!-- Feeder tunnel over the start of the belt. -->
    <geom class="trim" type="box" size="0.01 ${tunnelHalf} 0.12" pos="${BELT.x - BELT.halfWidth - 0.014} ${tunnelMid} ${TABLE_TOP + 0.1}"/>
    <geom class="trim" type="box" size="0.01 ${tunnelHalf} 0.12" pos="${BELT.x + BELT.halfWidth + 0.014} ${tunnelMid} ${TABLE_TOP + 0.1}"/>
    <geom class="trim" type="box" size="${BELT.halfWidth + 0.024} ${tunnelHalf} 0.01" pos="${BELT.x} ${tunnelMid} ${TABLE_TOP + 0.23}"/>
    <geom class="trim" type="box" size="${BELT.halfWidth + 0.024} 0.01 0.12" pos="${BELT.x} ${BELT.start - 0.01} ${TABLE_TOP + 0.1}"/>
    <!-- Reject bin: boxes the robot did not take drop off the end into it. -->
    <geom class="bin" size="${BELT.halfWidth + 0.03} 0.008 0.16" pos="${BELT.x} ${BELT.end - 0.008} 0.16"/>
    <geom class="bin" size="${BELT.halfWidth + 0.03} 0.008 0.13" pos="${BELT.x} ${BELT.end + 0.4} 0.13"/>
    <geom class="bin" size="0.008 0.2 0.13" pos="${BELT.x - BELT.halfWidth - 0.03} ${BELT.end + 0.2} 0.13"/>
    <geom class="bin" size="0.008 0.2 0.13" pos="${BELT.x + BELT.halfWidth + 0.03} ${BELT.end + 0.2} 0.13"/>
    <geom name="table_dst" class="scenery" type="box" size="0.3 0.14 0.02" pos="0 0.56 ${TABLE_TOP - 0.02}"/>
    <geom name="table_dst_leg" class="scenery" type="box" size="0.26 0.1 ${(TABLE_TOP - 0.04) / 2}" pos="0 0.56 ${(TABLE_TOP - 0.04) / 2}" rgba="0.36 0.33 0.3 1"/>

    <body name="base" pos="0 0 ${TABLE_TOP}">
      <geom class="housing" size="0.09 0.04" pos="0 0 0.04"/>
      <body name="link1" pos="0 0 0.08" gravcomp="1">
        ${armJoint(j1, '0 0 1', '-3.0 3.0')}
        <geom class="arm" type="cylinder" size="0.07 0.06" pos="0 0 0.06" mass="3.7"/>
        <body name="link2" pos="0 0 0.12" gravcomp="1">
          ${armJoint(j2, '0 1 0', '-1.9 1.9')}
          <geom class="housing" size="0.068 0.085" euler="1.5708 0 0" mass="1.5"/>
          <geom class="arm" type="capsule" size="0.05" fromto="0 0 0 0 0 0.42" mass="6.5"/>
          <body name="link3" pos="0 0 0.42" gravcomp="1">
            ${armJoint(j3, '0 1 0', '-2.7 2.7')}
            <geom class="housing" size="0.056 0.075" euler="1.5708 0 0" mass="1.0"/>
            <geom class="arm" type="capsule" size="0.042" fromto="0 0 0 0 0 0.2" mass="1.4"/>
            <body name="link4" pos="0 0 0.2" gravcomp="1">
              ${armJoint(j4, '0 0 1', '-3.0 3.0')}
              <geom class="housing" size="0.046 0.02" mass="0.3"/>
              <geom class="arm" type="capsule" size="0.038" fromto="0 0 0.02 0 0 0.19" mass="0.9"/>
              <body name="link5" pos="0 0 0.19" gravcomp="1">
                ${armJoint(j5, '0 1 0', '-2.2 2.2')}
                <geom class="housing" size="0.042 0.055" euler="1.5708 0 0" mass="0.8"/>
                <geom class="arm" type="cylinder" size="0.034 0.025" pos="0 0 0.04" mass="0.3"/>
                <body name="link6" pos="0 0 0.07" gravcomp="1">
                  ${armJoint(j6, '0 0 1', '-6.0 6.0')}
                  <geom class="housing" size="0.04 0.012" pos="0 0 0.012" mass="0.25"/>
                  <geom name="palm" class="arm" type="box" size="0.082 0.024 0.02" pos="0 0 0.044" mass="0.5" rgba="0.25 0.28 0.33 1"/>
                  <site name="tcp" pos="0 0 ${TCP_Z}" size="0.004" rgba="0 0 0 0"/>
                  <geom class="camera" type="box" size="0.011 0.026 0.005" pos="0 0.05 0.03" mass="0.02"/>
                  <geom class="camera" type="box" size="0.03 0.012 0.013" pos="${cam}" euler="${-CAMERA.tilt} 0 0" mass="0.06"/>
                  <geom class="camera" type="cylinder" size="0.0085 0.004" pos="${lens}" euler="${-CAMERA.tilt} 0 0" rgba="0.35 0.5 0.7 1" mass="0.005"/>
                  <camera name="${CAMERA.name}" pos="${cam}" fovy="${CAMERA.fovy}"
                          xyaxes="-1 0 0 0 ${Math.cos(CAMERA.tilt)} ${Math.sin(CAMERA.tilt)}"/>
                  <body name="finger1" pos="0 0 0.064" gravcomp="1">
                    <joint name="${f1.name}" class="finger" axis="1 0 0" actuatorfrcrange="${-f1.limit} ${f1.limit}"/>
                    <geom name="pad1" class="finger" size="0.008 0.014 0.035" pos="0.008 0 0.035" mass="0.08"/>
                  </body>
                  <body name="finger2" pos="0 0 0.064" gravcomp="1">
                    <joint name="${f2.name}" class="finger" axis="-1 0 0" actuatorfrcrange="${-f2.limit} ${f2.limit}"/>
                    <geom name="pad2" class="finger" size="0.008 0.014 0.035" pos="-0.008 0 0.035" mass="0.08"/>
                  </body>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
    ${boxes}
  </worldbody>

  <!-- Keeps the two fingers mirror images of each other, like a real
       parallel gripper driven by one screw. -->
  <equality>
    <joint joint1="${f1.name}" joint2="${f2.name}" solref="0.005 1"/>
  </equality>

  <actuator>
    ${servo(j1, big)}${servo(j2, big)}${servo(j3, big)}
    ${servo(j4, small)}${servo(j5, small)}${servo(j6, small)}
    <position name="${f1.name}_pos" joint="${f1.name}" kp="2500" ctrlrange="0 ${FINGER_MAX}"/>
    <position name="${f2.name}_pos" joint="${f2.name}" kp="2500" ctrlrange="0 ${FINGER_MAX}"/>
  </actuator>
</mujoco>`;
}
