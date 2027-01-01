import { $, api, problem } from './common.js';
import { createCamera } from './camera.js';
import { createDriving } from './driving.js';
import { createLive } from './live.js';
import { createStrategy } from './strategy.js';
import { createWheels } from './wheels.js';

const wait = ms => new Promise(done => setTimeout(done, ms));

async function connect() {
  for (;;) {
    try {
      return await api('setup');
    } catch {
      await wait(1000);
    }
  }
}

const setup = await connect();
const live = createLive(setup);
const strategy = createStrategy(setup, missionsChanged);
const pages = {
  strategy, live,
  wheels: createWheels(setup),
  driving: createDriving(setup, () => strategy.simulate()),
  camera: createCamera(setup, live),
};
let current = '';

function missionsChanged(names, choose) {
  strategy.missions(names);
  live.missions(names, choose);
  live.draw();
}

function showPage() {
  const name = location.hash.slice(1);
  current = name in pages ? name : 'strategy';
  for (const key in pages) $('page-' + key).hidden = key !== current;
  for (const link of document.querySelectorAll('nav a'))
    link.hash === '#' + current ? link.setAttribute('aria-current', 'page') : link.removeAttribute('aria-current');
  for (const key in pages) pages[key].show(key === current);
  scrollTo(0, 0);
}

function showStatus(state) {
  $('robot-status').textContent = state.robot === 'simulated' ? 'Simulated robot, nothing is connected'
    : !state.connected ? 'The robot does not answer'
      : state.tuning ? 'Robot connected, tuning version' : 'Robot connected, motor board has the match version';
}

async function watch() {
  for (;;) {
    try {
      const state = await api(live.query());
      live.take(state);
      showStatus(state);
    } catch {
      $('robot-status').textContent = 'No connection';
    }
    await wait(current === 'live' || current === 'camera' ? 100 : 400);
  }
}

$('stop').onclick = () => api('stop', {}).then(() => problem(), error => problem(error.message));
addEventListener('hashchange', showPage);
let width = innerWidth;
addEventListener('resize', () => {
  if (innerWidth === width) return;
  width = innerWidth;
  pages[current].draw();
});
missionsChanged(setup.missions);
showPage();
watch();
