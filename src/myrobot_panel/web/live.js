import { $, api, compareChart, deg, download, esc, mm, normalize, rad, work } from './common.js';
import { createMap } from './map.js';

const WORDS = {
  ALIGN: 'Turning to the point', DRIVE: 'Driving', BRAKE: 'Braking', SETTLE: 'Stopping', CREEP: 'Correcting slowly',
  ORIENT: 'Final turn', LOOK: 'Looking', GRIP: 'Gripper', HOLD: 'Waiting', PUSH: 'Pushing against the table edge', IDLE: 'Standing',
};
const SECONDS = 8, RADIUS = .033, HALF_TRACK = .132;
const T = 0, STEP = 1, STATE = 2, XX = 3, YY = 4, YAW = 5, V = 6, W = 7, LEFT = 8, RIGHT = 9, V_CMD = 10, W_CMD = 11;
const X_PLAN = 12, Y_PLAN = 13, YAW_PLAN = 14, LOADED = 15, WALLS = 16;

export function createLive(setup) {
  const map = createMap($('live-map'), setup);
  let samples = [], messages = [], mission = null, run = '0', count = 0, status = null, shown = false;

  function take(answer) {
    status = answer;
    if (answer.run !== run) {
      samples = [];
      mission = answer.mission;
      run = answer.run;
    }
    samples.push(...answer.samples);
    count = answer.count;
    messages = answer.messages;
    if (shown) draw();
  }

  const leftWanted = s => (s[V_CMD] - s[W_CMD] * HALF_TRACK) / RADIUS;
  const rightWanted = s => (s[V_CMD] + s[W_CMD] * HALF_TRACK) / RADIUS;

  function compare(s) {
    const signed = (v, digits) => (v > 0 && +v.toFixed(digits) ? '+' : '') + (+v.toFixed(digits) || 0).toFixed(digits).replace('-', '−');
    const row = (name, wanted, real, digits, factor = 1) => {
      const has = wanted !== null && wanted !== undefined;
      return `<tr><td>${name}</td><td>${has ? ((wanted * factor).toFixed(digits) * 1 || 0).toFixed(digits) : '–'}</td><td>${(+(real * factor).toFixed(digits) || 0).toFixed(digits)}</td><td>${has ? signed((real - wanted) * factor, digits) : '–'}</td></tr>`;
    };
    const turns = Math.round(s[YAW] / (2 * Math.PI)) * 2 * Math.PI;
    $('compare').tBodies[0].innerHTML =
      row('x, mm', s[X_PLAN], s[XX], 0, 1000) + row('y, mm', s[Y_PLAN], s[YY], 0, 1000) +
      row('Heading, °', s[YAW_PLAN] === null ? null : s[YAW_PLAN] - turns, s[YAW] - turns, 1, deg(1)) +
      row('Speed, m/s', s[V_CMD], s[V], 2) + row('Turning, °/s', s[W_CMD], s[W], 0, deg(1)) +
      row('Left wheel, rad/s', leftWanted(s), s[LEFT], 1) + row('Right wheel, rad/s', rightWanted(s), s[RIGHT], 1);
  }

  function charts() {
    const from = samples.at(-1)[T] - SECONDS, recent = samples.slice(-SECONDS * 22).filter(s => s[T] >= from);
    const line = (index, factor = 1) => recent.map(s => [s[T], s[index] === null ? null : s[index] * factor]);
    const draw = (id, wanted, real, least, factor = 1) => compareChart(id, { wanted: line(wanted, factor), real: line(real, factor), least, span: SECONDS });
    draw('live-v', V_CMD, V, .2);
    draw('live-w', W_CMD, W, 40, deg(1));
    draw('live-yaw', YAW_PLAN, YAW, 10, deg(1));
    draw('live-x', X_PLAN, XX, 60, 1000);
    draw('live-y', Y_PLAN, YY, 60, 1000);
    compareChart('live-off', {
      real: recent.filter(s => s[X_PLAN] !== null).map(s => [s[T], Math.hypot(s[XX] - s[X_PLAN], s[YY] - s[Y_PLAN]) * 1000]),
      least: 20, span: SECONDS, fromZero: true,
    });
  }

  function arrivals() {
    let last = null;
    const arrived = new Map();
    for (const s of samples) {
      if (last && last[STATE] === 'ORIENT' && s[STATE] !== 'ORIENT' && !arrived.has(last[STEP])) arrived.set(last[STEP], last);
      last = s;
    }
    return arrived;
  }

  function stops(current) {
    if (!mission) {
      $('stops').innerHTML = '<tr><td colspan="4">No mission started yet.</td></tr>';
      return;
    }
    const arrived = arrivals();
    $('stops').innerHTML = mission.steps.map(([name, x, y, yaw], i) => {
      const s = arrived.get(i), pose = (a, b, c) => `${mm(a)}, ${mm(b)}, ${(+deg(normalize(c)).toFixed(1) || 0)}°`;
      return `<tr class="${i === current ? 'on' : ''}"><td>${i + 1}. ${esc(name)}</td><td>${pose(x, y, yaw)}</td><td>${s ? pose(s[XX], s[YY], s[YAW]) : '–'}</td><td>${s ? `${mm(Math.hypot(s[XX] - x, s[YY] - y))} mm, ${Math.abs(deg(normalize(s[YAW] - yaw))).toFixed(1)}°` : '–'}</td></tr>`;
    }).join('');
  }

  function doing(s) {
    if (!status.connected) return 'The robot sends no position. Is it switched on?';
    if (!mission) return 'Choose a mission and press Start.';
    if (!status.running) return 'Standing, the mission has ended.';
    const step = mission.steps[s[STEP]];
    return `${WORDS[s[STATE]] || s[STATE]}, ${step ? `waypoint ${s[STEP] + 1} of ${mission.steps.length}, ${step[0]}` : 'going home'}`;
  }

  function draw() {
    if (!shown || !status) return;
    const s = samples.at(-1);
    $('start').disabled = status.running || !$('live-mission').value;
    $('csv').disabled = !samples.length;
    $('doing').textContent = s || !mission ? doing(s) : 'Starting';
    const walls = mission?.walls[s?.[WALLS] ?? 0] || setup.walls.yellow;
    map.showView();
    map.walls(walls);
    map.robot(s ? [s[XX], s[YY], s[YAW]] : mission?.start || setup.starts.yellow, s?.[LOADED]);
    map.dashed('wanted', s && s[X_PLAN] !== null ? [s[X_PLAN], s[Y_PLAN], s[YAW_PLAN]] : null, false);
    map.trail(samples.filter((_, i) => i % 3 === 0).map(q => [q[XX], q[YY]]));
    stops(s?.[STEP]);
    const list = messages.map(([t, text, bad]) => `<li${bad ? ' class="bad"' : ''}>${t.toFixed(1)} s&nbsp; ${esc(text)}</li>`).join('');
    if ($('messages').dataset.shown !== list) {
      $('messages').innerHTML = list;
      $('messages').dataset.shown = list;
      $('messages').scrollTop = 1e6;
    }
    if (s) {
      compare(s);
      charts();
    }
  }

  $('start').onclick = () => work($('start'), () => api('start', { name: $('live-mission').value }));
  $('csv').onclick = () => {
    const head = 't_s,waypoint,state,x_real,y_real,yaw_real,v_real,w_real,left_real,right_real,v_wanted,w_wanted,x_wanted,y_wanted,yaw_wanted';
    const rows = samples.map(s => [s[T], s[STEP] + 1, s[STATE], ...s.slice(XX, LOADED).map(v => v ?? '')].join(','));
    const when = new Date().toISOString().slice(0, 19).replace(/[T:]/g, '-');
    download(`${mission?.name || 'robot'}_${when}.csv`, head + '\n' + rows.join('\n') + '\n', 'text/csv');
  };
  $('live-mission').onchange = draw;

  return {
    take,
    draw,
    query: () => `state?run=${run}&seen=${count}`,
    now: () => ({ sample: samples.at(-1), mission }),
    show(on) {
      shown = on;
      draw();
    },
    missions(names, choose) {
      const current = choose || $('live-mission').value;
      $('live-mission').innerHTML = names.length ? names.map(n => `<option>${esc(n)}</option>`).join('') : '<option value="">no mission saved yet</option>';
      if (names.includes(current)) $('live-mission').value = current;
    },
  };
}
