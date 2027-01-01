import { $, api, changedTable, choices, clamp, compareChart, deg, work } from './common.js';

const VALUES = {
  kp_turn: ['Turning strength', '', .5, 1, 'How hard it turns for each degree that is left.', 'softer, slower', 'harder, can turn too far'],
  v_max: ['Top speed', 'm/s', .05, 2, 'The fastest it may drive.', 'slower, stops better', 'faster, rolls further'],
  a_max: ['Acceleration', 'm/s²', .05, 2, 'How quickly it gains and loses speed.', 'gentle', 'quick, wheels can slip'],
  kp_drive: ['Line keeping strength', '', .5, 1, 'How hard it steers back when it leaves its line.', 'comes back slowly', 'comes back fast, can swing'],
};
const T = 0, X = 1, Y = 2, YAW = 3, V = 4, W = 5;
const seconds = rows => rows.at(-1)[T], most = (rows, f) => Math.max(...rows.map(f));
const TESTS = {
  turn: {
    name: '1. Turn', how: 'The robot turns 90° on the spot.', keys: ['kp_turn'],
    graphs: [['Heading, °', r => deg(r[YAW]), 10], ['Turning speed, °/s', r => deg(r[W]), 20]],
    results: rows => [
      [seconds(rows), ' s', 1, 'for the turn'],
      [Math.max(0, deg(most(rows, r => r[YAW])) - 90), '°', 1, 'turned too far'],
      [Math.abs(deg(rows.at(-1)[YAW]) - 90), '°', 1, 'wrong at the end'],
    ],
    advice: ([time, over]) => over > 2 ? [false, `It turns ${over.toFixed(1)}° too far and comes back. Try lower.`]
      : time > 1.6 ? [false, 'It turns slowly. Try higher.'] : [true, 'Good: quick, and it does not turn too far.'],
  },
  line: {
    name: '2. Straight', how: 'The robot drives 1 m and stops.', keys: ['v_max', 'a_max'],
    graphs: [['Speed, m/s', r => r[V], .1], ['Distance driven, mm', r => r[X] * 1000, 60]],
    results: rows => [
      [seconds(rows), ' s', 1, 'for 1 m'],
      [Math.max(0, most(rows, r => r[X]) - 1) * 1000, ' mm', 0, 'rolled past the point'],
      [Math.hypot(rows.at(-1)[X] - 1, rows.at(-1)[Y]) * 1000, ' mm', 0, 'away at the end'],
    ],
    advice: ([time, over]) => over > 30 ? [false, `It rolls ${over.toFixed(0)} mm past the point and must come back. Try a lower top speed.`]
      : time > 5.8 ? [false, 'It is slow. Try a higher top speed or acceleration.'] : [true, 'Good: quick, and it stops near the point.'],
  },
  side: {
    name: '3. Stay on the line', keys: ['kp_drive'],
    how: 'The robot drives 1 m. After about 1.5 s, give it one small push to the side with your hand.',
    simulatedHow: 'The robot drives 1 m and gets one small push to the side (14°). On the real robot you push it by hand.',
    graphs: [['Beside the line, mm', r => r[Y] * 1000, 20], ['Heading, °', r => deg(r[YAW]), 10]],
    results: rows => {
      const side = Math.sign(rows.reduce((a, r) => Math.abs(r[Y]) > Math.abs(a) ? r[Y] : a, 0)) || 1;
      return [
        [most(rows, r => r[Y] * side) * 1000, ' mm', 0, 'furthest beside the line'],
        [Math.max(0, most(rows, r => -r[Y] * side)) * 1000, ' mm', 0, 'swung to the other side'],
        [seconds(rows), ' s', 1, 'for 1 m'],
      ];
    },
    advice: ([off, swing]) => off > 30 ? [false, `It moves ${off.toFixed(0)} mm off its line before it is back. Try higher.`]
      : swing > 5 ? [false, `It swings ${swing.toFixed(0)} mm to the other side. Try lower.`] : [true, 'Good: it comes back quickly and does not swing.'],
  },
};

export function createDriving(setup, savedChanged) {
  let saved = { ...setup.nav }, values = { ...setup.nav }, test = 'turn', shown = false;
  const runs = { turn: [], line: [], side: [] };
  const text = (key, value) => value.toFixed(VALUES[key][3]);

  function controls() {
    $('nav-values').innerHTML = TESTS[test].keys.map(key => {
      const [name, unit, step, , what, less, more] = VALUES[key], [low, high] = setup.navLimits[key];
      return `<div class="value"><h3>${name}</h3><p class="s">${what}</p><div class="big"><button class="btn" data-key="${key}" data-by="${-step}" aria-label="Lower ${name.toLowerCase()}">−</button><output id="nav-${key}"></output><button class="btn" data-key="${key}" data-by="${step}" aria-label="Higher ${name.toLowerCase()}">+</button></div><input type="range" data-key="${key}" min="${low}" max="${high}" step="${step}" aria-label="${name}${unit ? ', ' + unit : ''}"><div class="ends"><span>${less}</span><span>${more}</span></div></div>`;
    }).join('');
    showValues();
  }

  function showValues() {
    for (const key of TESTS[test].keys) {
      const note = [VALUES[key][1], values[key] === saved[key] ? '' : `saved ${text(key, saved[key])}`].filter(Boolean).join(', ');
      $('nav-' + key).innerHTML = `${text(key, values[key])}<small>${note || '&nbsp;'}</small>`;
      $('nav-values').querySelector(`input[data-key=${key}]`).value = values[key];
    }
    const rows = Object.keys(VALUES).filter(key => values[key] !== saved[key]).map(key => [`${VALUES[key][0]} (${key})`, text(key, saved[key]), text(key, values[key])]);
    $('nav-changed').innerHTML = changedTable(rows);
    $('save-nav').disabled = $('reset-nav').disabled = !rows.length;
  }

  function draw() {
    if (!shown) return;
    const about = TESTS[test], [now, before] = runs[test];
    $('test-how').textContent = setup.robot === 'simulated' && about.simulatedHow || about.how;
    about.graphs.forEach(([title, pick, least], i) => {
      $('drive-title-' + i).textContent = title;
      const line = rows => (rows || []).map(r => [r[T], pick(r)]);
      compareChart('drive-chart-' + i, { wanted: line(now?.wanted), real: line(now?.real), before: line(before?.real), least, height: 250 });
    });
    if (!now) {
      $('advice').textContent = 'Press “Drive the test” to start.';
      $('advice').className = 'say';
      $('drive-results').innerHTML = $('drove-with').textContent = '';
      return;
    }
    const results = about.results(now.real), old = before && about.results(before.real);
    const [good, advice] = now.problem ? [false, `It gives up before the point: ${now.problem}.`] : about.advice(results.map(r => r[0]));
    $('advice').textContent = advice;
    $('advice').className = good ? 'say' : 'say bad';
    $('drive-results').innerHTML = results.map(([value, unit, digits, name], i) =>
      `<div><b>${value.toFixed(digits)}${unit}</b><small>${name}${old ? `, before: ${old[i][0].toFixed(digits)}${unit}` : ''}</small></div>`).join('');
    $('drove-with').textContent = 'This test drove with ' + about.keys.map(key => `${VALUES[key][0].toLowerCase()} ${text(key, now.values[key])} ${VALUES[key][1]}`.trim()).join(' and ') + '.';
  }

  const set = (key, value) => {
    values[key] = clamp(+(+value).toFixed(3), ...setup.navLimits[key]);
    showValues();
  };
  $('nav-values').oninput = e => set(e.target.dataset.key, e.target.value);
  $('nav-values').onclick = e => {
    const { key, by } = e.target.closest('button')?.dataset || {};
    if (key) set(key, values[key] + +by);
  };
  choices('tests', 'test', Object.entries(TESTS).map(([key, { name }]) => [key, name]), 'turn', value => {
    test = value;
    controls();
    draw();
  });
  $('drive-test').onclick = () => work($('drive-test'), async () => {
    const name = test, used = { ...values };
    $('advice').textContent = 'Driving';
    $('advice').className = 'say';
    try {
      const answer = await api('drive_test', { test: name, nav: used });
      runs[name] = [{ ...answer, values: used }, runs[name][0]];
    } finally {
      draw();
    }
  });
  $('save-nav').onclick = () => work($('save-nav'), async () => {
    saved = (await api('save_nav', values)).nav;
    values = { ...saved };
    $('nav-saved').textContent = 'Saved in navigator.yaml. The robot keeps them after the next build.';
    savedChanged();
  }).then(showValues);
  $('reset-nav').onclick = () => {
    values = { ...saved };
    showValues();
  };
  controls();

  return { draw, show(on) { shown = on; draw(); } };
}
