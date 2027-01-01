import { $, api, changedTable, chart, choices, clamp, clone, ticks, work } from './common.js';

const VALUES = {
  ks: ['kS', 'power to start moving', .5, 1],
  kv: ['kV', 'power for each rad/s', .1, 1],
  kp: ['kP', 'reaction to the error now', 1, 0],
  ki: ['kI', 'removes the error that stays', 1, 0],
};
const WANTED = 1, REAL = 2;

export function createWheels(setup) {
  const limits = setup.gainLimits;
  let saved = clone(setup.gains), gains = clone(setup.gains), side = 'L', measured = null, shown = false;
  const tests = { L: [], R: [] };

  function sliders() {
    $('gains').innerHTML = Object.entries(VALUES).map(([key, [name, what, step, digits]]) =>
      `<label class="slider"><span>${name}</span><output>${gains[side][key].toFixed(digits)}</output><input type="range" data-key="${key}" min="${limits[key][0]}" max="${limits[key][1]}" step="${step}" value="${gains[side][key]}"><small>${what}</small></label>`).join('');
  }

  function changes() {
    const rows = ['L', 'R'].flatMap(s => Object.entries(VALUES).filter(([key]) => gains[s][key] !== saved[s][key])
      .map(([key, [name]]) => [`${name} ${s === 'L' ? 'left' : 'right'}`, saved[s][key], gains[s][key]]));
    $('gains-changed').innerHTML = changedTable(rows);
    $('save-gains').disabled = $('reset-gains').disabled = !rows.length;
  }

  function judge({ rows, speed }) {
    const on = rows.filter(r => r[WANTED]), tail = on.slice(-Math.ceil(on.length / 4));
    const off = on.filter(r => Math.abs(r[REAL] - speed) > .07 * speed), last = off.at(-1)?.[0] ?? on[0][0];
    return {
      over: Math.max(0, Math.max(...on.map(r => r[REAL])) / speed - 1),
      settled: last >= on.at(-1)[0] - .05 ? null : last - on[0][0],
      left: tail.reduce((sum, r) => sum + r[REAL], 0) / tail.length / speed - 1,
    };
  }

  function draw() {
    if (!shown) return;
    const [now, before] = tests[side];
    $('measured').hidden = !measured;
    if (!now) {
      $('wheel-chart').innerHTML = '';
      $('wheel-results').innerHTML = '';
      return;
    }
    const line = (rows, index) => rows.map(r => [r[0], r[index]]);
    const top = Math.max(4, ...[now, before].filter(Boolean).flatMap(t => t.rows.map(r => r[REAL]))) * 1.08;
    const low = Math.min(0, ...now.rows.map(r => r[REAL]));
    chart('wheel-chart', 290, [
      ...before ? [{ name: 'test before', color: 'var(--soft)', width: 2, points: line(before.rows, REAL) }] : [],
      { name: 'real', color: 'var(--real)', points: line(now.rows, REAL) },
      { name: 'wanted', color: 'var(--ink)', width: 2, dash: '6 5', points: line(now.rows, WANTED) },
    ], { x0: 0, x1: 2.5, y0: low, y1: top, ys: ticks(low, top), xs: [0, .5, 1, 1.5, 2, 2.5], unit: 's' });
    const { over, settled, left } = judge(now);
    $('wheel-results').innerHTML = [
      [Math.round(over * 100) + ' %', 'too fast at the top'],
      [settled === null ? 'never' : settled.toFixed(2) + ' s', 'until it stays within 7 %'],
      [(left >= 0 ? '+' : '−') + Math.abs(left * 100).toFixed(1) + ' %', 'error at the end'],
    ].map(([value, text]) => `<div><b>${value}</b><small>${text}</small></div>`).join('');
    if (measured) drawMeasured();
  }

  function drawMeasured() {
    const { points, ks, kv } = measured, use = gains[side];
    const x1 = Math.max(...points.map(p => p[0])) * 1.08, y1 = Math.max(...points.map(p => p[1])) * 1.12;
    chart('measure-chart', 230, [
      { name: 'measured line', color: 'var(--real)', points: [[0, ks], [x1, ks + kv * x1]] },
      { name: 'values in use', color: 'var(--ink)', width: 2, dash: '6 5', points: [[0, use.ks], [x1, use.ks + use.kv * x1]] },
    ], { x0: 0, x1, y0: 0, y1, ys: ticks(0, y1), xs: ticks(0, x1), unit: 'rad/s', dots: points });
    $('measure-text').textContent = `kS ${ks.toFixed(1)} and kV ${kv.toFixed(1)}. In use: ${use.ks.toFixed(1)} and ${use.kv.toFixed(1)}.`;
  }

  const speedText = () => { $('speed-text').textContent = `${(+$('speed').value).toFixed(1)} rad/s = ${($('speed').value * .033).toFixed(2)} m/s`; };
  choices('side', 'side', [['L', 'Left'], ['R', 'Right']], 'L', value => {
    side = value;
    measured = null;
    sliders();
    draw();
  });
  $('gains').oninput = e => {
    const { key } = e.target.dataset;
    gains[side][key] = +e.target.value;
    e.target.previousElementSibling.textContent = gains[side][key].toFixed(VALUES[key][3]);
    changes();
  };
  $('speed').oninput = speedText;
  $('wheel-test').onclick = () => work($('wheel-test'), async () => {
    const tested = side, answer = await api('wheel_test', { side, gains: gains[side], speed: +$('speed').value });
    tests[tested] = [answer, tests[tested][0]];
    draw();
  });
  $('measure').onclick = () => work($('measure'), async () => {
    const asked = side, answer = await api('measure', { side, gains: gains[side] });
    if (asked !== side) return;
    measured = answer;
    draw();
    drawMeasured();
    $('measured').scrollIntoView({ block: 'nearest' });
  });
  $('use-measured').onclick = () => {
    gains[side].ks = clamp(Math.round(measured.ks * 2) / 2, ...limits.ks);
    gains[side].kv = clamp(+measured.kv.toFixed(1), ...limits.kv);
    sliders();
    changes();
    drawMeasured();
  };
  $('save-gains').onclick = () => work($('save-gains'), async () => {
    saved = (await api('save_gains', gains)).gains;
    $('gains-saved').textContent = 'Saved in gains.h. Now build and flash the match version, then check that the green LED blinks slowly.';
    gains = clone(saved);
  }).then(changes);
  $('reset-gains').onclick = () => {
    gains = clone(saved);
    sliders();
    changes();
  };
  $('wheel-note').textContent = setup.robot === 'simulated'
    ? 'No robot connected: this is an example motor, only to try the page. Its numbers are not from our motors.'
    : 'Lift the robot so that the wheels turn freely. The motor board needs the tuning version: its green LED blinks fast.';
  sliders();
  changes();
  speedText();

  return { draw, show(on) { shown = on; draw(); } };
}
