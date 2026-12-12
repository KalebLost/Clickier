// Entry point: wires the simulation to the 3D view, the panel and the controls.

import { Sim } from './sim.js';
import { View } from './view.js';
import { Panel, formatJoint } from './panel.js';

const $ = (id) => document.getElementById(id);
const loading = $('loading');

async function start() {
  const sim = await Sim.create({ seed: (Math.random() * 2 ** 31) | 0 });
  const view = new View(sim, $('viewport'));
  if (window.innerWidth < 600) {
    // Eight floating labels crowd a phone screen; the panel below has the numbers.
    $('show-labels').checked = false;
    view.show.labels = false;
  }
  const panel = new Panel(sim, $('rows'), { onHoverJoint: (name) => view.highlight(name) });
  loading.hidden = true;
  window.robotSim = sim; // handy from the browser console

  let paused = false;
  let speed = 1;
  let owed = 0; // simulated seconds still to run to keep up with the clock
  let last = performance.now();
  const stats = { rate: 1, paused: false };
  let rateSim = 0, rateWall = 0;

  const advance = (steps) => {
    for (let i = 0; i < steps; i++) {
      sim.step();
      panel.sample();
    }
  };

  const setPaused = (p) => {
    paused = stats.paused = p;
    $('btn-pause').textContent = p ? 'Play' : 'Pause';
    $('btn-step').disabled = !p;
  };
  $('btn-pause').addEventListener('click', () => setPaused(!paused));
  $('btn-step').addEventListener('click', () => advance(Math.round(0.02 / sim.dt)));
  $('btn-reset').addEventListener('click', () => {
    sim.reset();
    panel.clear();
    owed = 0;
  });
  $('speed').addEventListener('change', (e) => { speed = Number(e.target.value); });
  $('mass').addEventListener('input', (e) => {
    const k = Number(e.target.value);
    $('mass-out').textContent = `×${k}`;
    sim.setMassScale(k);
  });
  $('belt').addEventListener('input', (e) => {
    const v = Number(e.target.value);
    $('belt-out').textContent = `${v.toFixed(2)} m/s`;
    sim.setBeltSpeed(v);
  });
  $('delay').addEventListener('input', (e) => {
    const ms = Number(e.target.value);
    $('delay-out').textContent = `${ms} ms`;
    sim.cameraDelay = ms / 1000;
  });
  $('aim').addEventListener('change', (e) => { sim.predict = e.target.value === 'predict'; });
  $('cam-mode').addEventListener('change', (e) => {
    view.cameraMode = e.target.value;
    view.cam.painted = null; // repaint the depth picture straight away
  });
  for (const key of ['torque', 'speed', 'contact', 'labels', 'camera']) {
    $(`show-${key}`).addEventListener('change', (e) => { view.show[key] = e.target.checked; });
  }
  window.addEventListener('keydown', (e) => {
    if (e.code === 'Space' && !e.target.closest('button, input, label')) {
      e.preventDefault();
      setPaused(!paused);
    }
  });

  let frameNo = 0;
  const frame = (now) => {
    const wall = Math.min(0.05, (now - last) / 1000); // ignore long stalls (hidden tab)
    last = now;
    if (!paused) {
      owed += wall * speed;
      const steps = Math.min(Math.floor(owed / sim.dt), 200);
      advance(steps);
      owed -= steps * sim.dt;
      if (owed > 0.1) owed = 0; // machine cannot keep up: slow down rather than spiral
      rateSim += steps * sim.dt;
      rateWall += wall;
      if (rateWall > 0.5) {
        stats.rate = rateSim / rateWall;
        rateSim = rateWall = 0;
      }
    }
    view.render(formatJoint);
    if (frameNo++ % 2 === 0) panel.draw(stats);
    requestAnimationFrame(frame);
  };
  requestAnimationFrame(frame);
}

start().catch((err) => {
  console.error(err);
  loading.hidden = false;
  loading.classList.add('error');
  loading.textContent = location.protocol === 'file:'
    ? 'This page has to be served by a web server. Run "python3 -m http.server" in this folder and open the address it prints.'
    : `The simulation could not start: ${err.message || err}`;
});
