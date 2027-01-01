import { $, HOT, INK, YELLOW, api, clamp, clone, deg, esc, mm, normalize, problem, rad, setField, work } from './common.js';
import { createMap } from './map.js';

const TASKS = {
  '': ['none', 'none'],
  APPROACH_WALL: ['Touch a wall', 'touch a wall'],
  PICK_WALL: ['Take a wall', 'take a wall'],
  PLACE_WALL: ['Place the wall', 'place the wall'],
  CORRECT_TAG: ['Correct position: floor tag', 'correct position, floor tag'],
  CORRECT_EDGE: ['Correct position: table edge', 'correct position, table edge'],
};
const MATCH = 100, MOTORS_OFF = 99, STORE = 'robot-panel-strategy';
const waypoint = (name, x, y, yaw, more = {}) => ({ name, x, y, yaw, backward: false, speed: 0, hold: 0, task: '', ...more });
const EXAMPLE = {
  name: 'my_strategy', team: 'yellow', stepBack: .15, homeBy: 95, selected: 0,
  steps: [
    waypoint('take W1', .75, .64, -90, { task: 'PICK_WALL' }),
    waypoint('turn point 1', .4, 1, 0, { backward: true }),
    waypoint('build C3', .634, 1, 0, { task: 'PLACE_WALL' }),
    waypoint('leave', .35, 1, 0, { backward: true }),
    waypoint('take W7', .75, 1.36, 90, { task: 'PICK_WALL' }),
    waypoint('turn point 2', .4, 1.12, 45, { backward: true }),
    waypoint('build C4', .527, 1.276, 45, { task: 'PLACE_WALL' }),
  ],
};

const mirror = p => ({ ...p, x: +(3 - p.x).toFixed(4), yaw: p.yaw > 0 ? 180 - p.yaw : p.yaw === 0 ? 180 : -180 - p.yaw });
const mirrorPose = ([x, y, yaw]) => [round(3 - x), y, round(normalize(Math.PI - yaw))];
const round = v => +v.toFixed(4);

export function createStrategy(setup, missionsChanged) {
  const map = createMap($('map'), setup);
  let plan = clone(EXAMPLE), result = null, past = [], adding = false;
  let now = 0, playing = false, fast = false, before = 0, shown = false;
  let running = false, waiting = false, savedText = null, slowTimer = 0;

  const selected = () => plan.steps[plan.selected];
  const keep = () => { try { localStorage.setItem(STORE, JSON.stringify(plan)); } catch { } };
  const remember = () => {
    const text = JSON.stringify(plan);
    if (past.at(-1) !== text) past.push(text);
    if (past.length > 60) past.shift();
  };
  const startPose = () => plan.start || setup.starts[plan.team];
  const castles = () => setup.castles.map(([x, y, yaw]) => plan.team === 'blue' ? mirror({ x, y, yaw }) : { x, y, yaw });
  const floorTags = () => setup.floorTags.map(([x, y]) => plan.team === 'blue' ? [3 - x, y] : [x, y]);

  function missionData() {
    const [x, y, yaw] = startPose();
    return {
      mission: plan.name, team: plan.team, start: { x, y, yaw }, step_back: plan.stepBack, home_by: plan.homeBy,
      steps: plan.steps.map(s => ({
        name: s.name, x: s.x, y: s.y, yaw: round(rad(s.yaw)), backward: s.backward, speed: s.speed, hold: s.hold,
        ...s.task ? { task: s.task } : {},
      })),
    };
  }

  function fromMission(data) {
    const points = data.points || {};
    return {
      name: data.mission, team: data.team || 'yellow', stepBack: data.step_back || 0, homeBy: data.home_by || 95, selected: 0,
      start: [data.start.x, data.start.y, data.start.yaw],
      steps: data.steps.map((s, i) => {
        const place = s.goto ? points[s.goto] : s;
        return waypoint(String(s.name || s.goto || 'wp_' + (i + 1)), +place.x, +place.y, +deg(normalize(s.yaw || 0)).toFixed(1),
          { backward: !!s.backward, speed: +s.speed || 0, hold: +s.hold || 0, task: s.task || '' });
      }),
    };
  }

  async function simulate() {
    if (running) {
      waiting = true;
      return;
    }
    running = true;
    try {
      do {
        waiting = false;
        const sent = JSON.stringify(missionData()), count = plan.steps.length;
        const answer = await api('simulate', JSON.parse(sent));
        if (waiting || count !== plan.steps.length) continue;
        result = { ...answer, count };
        now = Math.min(now, result.end);
      } while (waiting);
      if (shown) draw();
    } catch (error) {
      problem(error.message);
    } finally {
      running = false;
    }
    clearTimeout(slowTimer);
    slowTimer = setTimeout(slowMotors, 300);
  }

  async function slowMotors() {
    const asked = result;
    if (!asked?.ok || running) return;
    try {
      asked.slow = (await api('slow_motors', missionData())).end;
      if (shown && asked === result) drawResult();
    } catch (error) {
      problem(error.message);
    }
  }

  function changed() {
    playing = false;
    keep();
    if (result && result.count !== plan.steps.length) result = null;
    draw();
    simulate();
  }

  const change = action => { remember(); action(); changed(); };
  const legOf = index => result?.legs.find(leg => leg.step === index);
  const legEnd = leg => result.legs[result.legs.indexOf(leg) + 1]?.t ?? result.end;
  const nameOf = index => plan.steps[index]?.name ?? 'go home';
  const gridStep = () => map.view.zoom >= 8 ? .001 : map.view.zoom >= 2 ? .005 : .01;

  function select(index) {
    plan.selected = clamp(index, 0, plan.steps.length - 1);
    const leg = legOf(plan.selected);
    if (leg && !playing) now = leg.t;
    keep();
    draw();
  }

  function drawPlan() {
    const { line, X, Y } = map, u = map.unit(), s = selected();
    const noTime = index => legOf(index)?.skipped === 'no time';
    let from = startPose();
    let route = plan.steps.map((p, i) => {
      const to = [p.x, p.y], dash = p.backward ? ` stroke-dasharray="${3 * u} ${5 * u}"` : '';
      const text = `<g${noTime(i) ? ' opacity=".3"' : ''}>${line(from, to, '#fff', 7)}${line(from, to, INK, 2.6, dash)}</g>`;
      from = to;
      return text;
    }).join('') + (result ? result.way.slice(1).map((to, i) => line(result.way[i], to, '#fff', 8) + line(result.way[i], to, '#00508c', 5)).join('') : '');
    if (result?.crash) {
      const [, x, y] = result.frames.at(-1);
      route += `<circle cx="${X(x)}" cy="${Y(y)}" r="260" fill="none" stroke="${HOT}" stroke-width="${5 * u}"/>`;
    }
    map.put('plan', route);
    map.put('names', castles().map((c, i) => map.label('C' + (i + 1), c.x, c.y, YELLOW)).join('') +
      (s.task === 'CORRECT_TAG' ? floorTags().map(([x, y], i) => map.label('T' + (i + 1), x, y, '#fff')).join('') : ''));

    const tip = [s.x + .24 * Math.cos(rad(s.yaw)), s.y + .24 * Math.sin(rad(s.yaw))];
    const order = plan.steps.map((_, i) => i).filter(i => i !== plan.selected).concat(plan.selected);
    map.put('points', line([s.x, s.y], tip, HOT, 4) +
      `<circle class="grab" data-tip="1" tabindex="0" role="button" aria-label="Heading of ${esc(s.name)}, ${s.yaw} degrees" cx="${X(tip[0])}" cy="${Y(tip[1])}" r="${11 * u}" fill="${HOT}" stroke="#fff" stroke-width="${3 * u}"/>` +
      order.map(i => {
        const p = plan.steps[i], on = i === plan.selected;
        return `<g class="grab"${noTime(i) ? ' opacity=".45"' : ''} data-point="${i}" tabindex="0" role="button" aria-label="Waypoint ${i + 1}, ${esc(p.name)}"><circle cx="${X(p.x)}" cy="${Y(p.y)}" r="${14 * u}" fill="${on ? INK : '#fff'}" stroke="${on ? YELLOW : INK}" stroke-width="${3 * u}"/><text x="${X(p.x)}" y="${Y(p.y) + 5 * u}" font-size="${15 * u}" font-weight="750" text-anchor="middle" fill="${on ? YELLOW : INK}">${i + 1}</text></g>`;
      }).join(''));
    const loaded = !!result?.frames.find(f => f[5] === plan.selected)?.[6];
    map.dashed('ghost', [s.x, s.y, rad(s.yaw)], loaded, YELLOW);
    if (result) map.sweep(result.frames);
  }

  function verdict() {
    if (!result) return ['Simulating', false];
    const end = result.end.toFixed(1), late = result.legs.filter(l => l.skipped === 'no time');
    const wrong = result.legs.find(l => l.skipped && l.skipped !== 'no time');
    if (result.crash) return [`Crash after ${result.crash[0].toFixed(1)} s, on the way of “${nameOf(result.legs.at(-1).step)}”: it hits ${result.crash[1]}.`, true];
    if (result.failed) return [`Stops after ${end} s: ${result.failed}.`, true];
    if (wrong) return [`“${nameOf(wrong.step)}” does not work: ${wrong.skipped}. The robot goes home after ${end} s.`, true];
    if (!result.home) return [`Ends after ${end} s, but not in the home square.`, true];
    if (late.length) return [`Not enough time for ${late.map(l => l.step + 1).join(', ')}. The robot skips them and is home after ${end} s.`, result.end > MOTORS_OFF];
    return [`Works: home after ${end} s, nothing is hit.`, result.end > MOTORS_OFF];
  }

  function drawResult() {
    const [text, bad] = verdict();
    $('verdict').textContent = text;
    $('verdict').className = bad ? 'bad' : '';
    if (!result) return;
    const scale = Math.max(MATCH, result.end);
    $('total').textContent = result.ok
      ? `${result.end.toFixed(1)} of 100 s used${result.slow ? `, about ${result.slow.toFixed(0)} s with slow motors` : ''}`
      : `The mission stops after ${result.end.toFixed(1)} s`;
    $('line').innerHTML = result.legs.map(leg => {
      const time = legEnd(leg) - leg.t, width = time / scale * 100;
      const kind = (leg.skipped ? 'skipped ' : '') + (leg.step === plan.selected ? 'on' : '');
      return `<button type="button" data-step="${leg.step}" class="${kind}" style="width:${width.toFixed(2)}%" aria-label="${esc(nameOf(leg.step))}, ${time.toFixed(1)} seconds">${width > 2.6 ? leg.step < result.count ? leg.step + 1 : 'home' : ''}</button>`;
    }).join('') + `<i class="limit" style="left:${plan.homeBy / scale * 100}%"></i><i id="cursor"></i>`;
    const home = legOf(result.count);
    $('steps').innerHTML = plan.steps.map((s, i) => {
      const leg = legOf(i);
      const action = leg?.tag ? `${s.task === 'PICK_WALL' ? 'take' : 'place'} wall ${leg.tag}` : TASKS[s.task][1];
      const time = !leg ? '–' : leg.skipped ? 'skipped' : (legEnd(leg) - leg.t).toFixed(1) + ' s';
      return `<tr class="${i === plan.selected ? 'on' : ''}"><td><button type="button" data-step="${i}">${i + 1}. ${esc(s.name)}</button></td><td>${action}</td><td>${s.backward ? 'backward' : 'forward'}</td><td>${time}</td></tr>`;
    }).join('') + (home ? `<tr><td>Go home</td><td>by itself</td><td>free path</td><td>${(legEnd(home) - home.t).toFixed(1)} s</td></tr>` : '');
    $('text').textContent = result.text;
    const gap = result.gaps[plan.selected], free = Math.round(gap[0] * 1000);
    $('gap').textContent = free <= 0 ? `Here the robot hits ${gap[1]}.` : `Free space here: ${free} mm to ${gap[1]}.`;
    $('gap').style.color = free < 20 ? HOT : '';
    drawSaved();
  }

  function drawSaved() {
    const file = `${plan.opened}.yaml`;
    $('saved').textContent = savedText === null ? 'Not saved yet.'
      : savedText === result.text ? `Saved as ${file}.` : `Changed since it was saved as ${file}.`;
  }

  function drawForm() {
    const s = selected();
    for (const [id, value] of Object.entries({
      'mission-name': plan.name, team: plan.team, 'step-back': mm(plan.stepBack), 'home-by': plan.homeBy,
      'f-name': s.name, 'f-x': mm(s.x), 'f-y': mm(s.y), 'f-yaw': s.yaw, 'f-backward': s.backward ? 1 : 0,
      'f-task': s.task, 'f-hold': s.hold,
    })) setField(id, value);
    if (![...$('f-speed').options].some(o => +o.value === s.speed)) $('f-speed').add(new Option(s.speed));
    setField('f-speed', [...$('f-speed').options].find(o => +o.value === s.speed).value);
    $('undo').disabled = !past.length;
    $('delete').disabled = plan.steps.length < 2;
    $('earlier').disabled = !plan.selected;
    $('later').disabled = plan.selected === plan.steps.length - 1;
    if (document.activeElement !== $('f-place')) drawPlaces();
  }

  function inFrontOf([x, y, yaw], from) {
    const way = yaw ? from.x < x ? 0 : 180 : y < 1 ? -90 : 90, far = .055 + setup.standoff;
    return { x: x - far * Math.cos(rad(way)), y: y - far * Math.sin(rad(way)), yaw: way };
  }

  function places() {
    const s = selected(), [x, y, yaw] = startPose(), c = Math.cos(rad(s.yaw)), q = Math.sin(rad(s.yaw));
    return [
      ...setup.walls[plan.team].map(w => ({ group: 'Stone walls', name: 'Wall ' + w[3], order: +w[3].slice(1), to: inFrontOf(w, s) })).sort((a, b) => a.order - b.order),
      ...castles().map((p, i) => ({
        group: 'Places to build', name: 'Castle C' + (i + 1),
        to: { x: p.x - setup.wallCentre * Math.cos(rad(p.yaw)), y: p.y - setup.wallCentre * Math.sin(rad(p.yaw)), yaw: p.yaw },
      })),
      { group: 'Start', name: 'Start position', to: { x, y, yaw: deg(yaw) } },
      ...s.task === 'CORRECT_TAG' ? floorTags().map(([a, b], i) => ({ group: 'Floor tags', name: 'Floor tag T' + (i + 1), to: { x: a - .6 * c, y: b - .6 * q, yaw: s.yaw } })) : [],
    ];
  }

  function drawPlaces() {
    const s = selected(), list = places();
    const here = list.findIndex(({ to }) => Math.hypot(to.x - s.x, to.y - s.y) < .0008 && Math.abs(normalize(rad(to.yaw - s.yaw))) < .01);
    $('f-place').innerHTML = `<option value="">${here < 0 ? 'choose a wall or a castle' : 'another place'}</option>` +
      [...new Set(list.map(p => p.group))].map(group => `<optgroup label="${group}">${list.map((p, i) => p.group === group ? `<option value="${i}">${p.name}</option>` : '').join('')}</optgroup>`).join('');
    $('f-place').value = here < 0 ? '' : here;
  }

  function drawMoment() {
    if (!result) return;
    now = clamp(now, 0, result.end);
    let low = 0, high = result.frames.length - 1;
    while (low < high) {
      const middle = (low + high + 1) >> 1;
      if (result.frames[middle][0] <= now + 1e-6) low = middle;
      else high = middle - 1;
    }
    const [, x, y, yaw, , , loaded, walls] = result.frames[low];
    map.robot([x, y, yaw], loaded);
    map.layer.robot.setAttribute('opacity', map.view.zoom > 1 && !playing ? .45 : 1);
    map.walls(result.walls[walls], result.crash && low === result.frames.length - 1 ? result.crash[2] : '');
    map.trail(result.frames.slice(0, low + 1).filter((_, i) => i % 2 === 0 || i === low).map(f => [f[1], f[2]]));
    $('time').value = now / result.end * 1000;
    $('clock').textContent = `${now.toFixed(1)} / ${result.end.toFixed(0)} s`;
    $('play').textContent = playing ? 'Pause' : now >= result.end - 1e-6 ? 'Replay' : 'Play';
    if ($('cursor')) $('cursor').style.left = now / Math.max(MATCH, result.end) * 100 + '%';
  }

  function drawZoom() {
    map.showView();
    $('zoom-out').disabled = map.view.zoom === 1;
    $('zoom-in').disabled = map.view.zoom === 16;
    $('zoom-text').textContent = `${map.view.zoom} ×, dragging moves ${1000 * gridStep()} mm at a time`;
  }

  function draw() {
    if (!shown) return;
    drawZoom();
    drawPlan();
    drawResult();
    drawForm();
    drawMoment();
  }

  function tick(time) {
    if (!playing || !result || !shown) return;
    now += clamp((time - before) / 1000, 0, .1) * (fast ? 4 : 1);
    before = time;
    if (now >= result.end) playing = false;
    drawMoment();
    requestAnimationFrame(tick);
  }

  const zoom = factor => { map.zoomTo(map.view.zoom * factor, selected().x, selected().y); draw(); };
  $('zoom-in').onclick = () => zoom(2);
  $('zoom-out').onclick = () => zoom(.5);
  $('zoom-all').onclick = () => zoom(0);
  $('play').onclick = () => {
    if (!result) return;
    playing = !playing;
    if (playing) {
      if (now >= result.end - 1e-6) now = 0;
      before = performance.now();
      requestAnimationFrame(tick);
    }
    drawMoment();
  };
  $('fast').onclick = () => {
    fast = !fast;
    $('fast').setAttribute('aria-pressed', fast);
    $('fast').classList.toggle('k', fast);
  };
  $('time').oninput = e => { playing = false; now = e.target.value / 1000 * (result?.end || 0); drawMoment(); };
  $('line').onclick = $('steps').onclick = e => {
    const button = e.target.closest('[data-step]');
    if (button) select(+button.dataset.step);
  };

  const snap = (value, most) => +clamp(Math.round(value / gridStep()) * gridStep(), 0, most).toFixed(3);
  let held = null, grip = [0, 0], pan = null;
  function setAdding(on) {
    adding = on;
    $('add').setAttribute('aria-pressed', on);
    $('add').classList.toggle('k', on);
    $('add').textContent = on ? 'Now tap the table' : 'Add a waypoint';
    map.svg.classList.toggle('adding', on);
  }
  map.svg.addEventListener('pointerdown', e => {
    const target = e.target.closest('.grab'), [x, y] = map.point(e);
    if (adding) {
      e.preventDefault();
      setAdding(false);
      return change(() => plan.steps.splice(++plan.selected, 0, waypoint('point ' + (plan.steps.length + 1), snap(x, 3), snap(y, 2), plan.steps[plan.selected - 1].yaw)));
    }
    if (!target) {
      if (map.view.zoom === 1) return;
      pan = [e.clientX, e.clientY, map.view.x, map.view.y];
    } else {
      remember();
      held = target.dataset.tip ? 'tip' : 'point';
      if (held === 'point') {
        const s = plan.steps[+target.dataset.point];
        grip = [s.x - x, s.y - y];
        if (+target.dataset.point !== plan.selected) select(+target.dataset.point);
      }
    }
    map.svg.setPointerCapture(e.pointerId);
    e.preventDefault();
  });
  map.svg.addEventListener('pointermove', e => {
    const [x, y] = map.point(e), s = selected();
    $('pointer').textContent = `x ${mm(clamp(x, 0, 3))}, y ${mm(clamp(y, 0, 2))} mm`;
    if (pan) {
      map.view.x = pan[2] - (e.clientX - pan[0]) * map.unit();
      map.view.y = pan[3] - (e.clientY - pan[1]) * map.unit();
      return map.showView();
    }
    if (!held) return;
    if (held === 'tip') {
      const fine = map.view.zoom >= 4 ? 1 : 5, yaw = Math.round(deg(Math.atan2(y - s.y, x - s.x)) / fine) * fine;
      if (yaw === s.yaw) return;
      s.yaw = yaw;
    } else {
      const to = [snap(x + grip[0], 3), snap(y + grip[1], 2)];
      if (to[0] === s.x && to[1] === s.y) return;
      [s.x, s.y] = to;
    }
    changed();
  });
  for (const name of ['pointerup', 'pointercancel']) map.svg.addEventListener(name, () => { held = pan = null; });
  map.svg.addEventListener('keydown', e => {
    const target = e.target.closest('.grab');
    if (!target) return;
    const index = target.dataset.point;
    if (index !== undefined && (e.key === 'Enter' || e.key === ' ')) {
      e.preventDefault();
      return select(+index);
    }
    const way = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] }[e.key];
    if (!way) return;
    e.preventDefault();
    change(() => {
      if (index === undefined) {
        const s = selected();
        s.yaw = Math.round(deg(normalize(rad(s.yaw + (way[1] - way[0]) * (e.shiftKey ? 10 : 1)))));
      } else {
        plan.selected = +index;
        const s = selected(), far = e.shiftKey ? .01 : .001;
        s.x = clamp(+(s.x + way[0] * far).toFixed(3), 0, 3);
        s.y = clamp(+(s.y + way[1] * far).toFixed(3), 0, 2);
      }
    });
    map.svg.querySelector(index === undefined ? '[data-tip]' : `[data-point="${index}"]`)?.focus();
  });

  $('add').onclick = () => setAdding(!adding);
  $('undo').onclick = () => {
    if (!past.length) return;
    plan = JSON.parse(past.pop());
    changed();
  };
  $('example').onclick = () => change(() => {
    const { name, team } = plan;
    plan = { ...clone(EXAMPLE), name, team };
    if (team === 'blue') plan.steps = plan.steps.map(mirror);
  });
  $('delete').onclick = () => change(() => {
    plan.steps.splice(plan.selected, 1);
    plan.selected = Math.min(plan.selected, plan.steps.length - 1);
  });
  const move = by => change(() => {
    const from = plan.selected, to = from + by;
    [plan.steps[from], plan.steps[to]] = [plan.steps[to], plan.steps[from]];
    plan.selected = to;
  });
  $('earlier').onclick = () => move(-1);
  $('later').onclick = () => move(1);

  const number = (text, low, high, old) => text.trim() !== '' && isFinite(+text) ? clamp(+text, low, high) : old;
  const field = (id, set) => $(id).addEventListener('change', e => {
    const value = e.target.value;
    e.target.blur();
    change(() => set(value, selected()));
  });
  field('team', v => {
    if (v === plan.team) return;
    plan.team = v;
    plan.steps = plan.steps.map(mirror);
    if (plan.start) plan.start = mirrorPose(plan.start);
  });
  field('step-back', v => { plan.stepBack = number(v, 0, 400, mm(plan.stepBack)) / 1000; });
  field('home-by', v => { plan.homeBy = number(v, 10, 100, plan.homeBy); });
  field('mission-name', v => { plan.name = v.trim().toLowerCase().replace(/[^a-z0-9_-]+/g, '_').replace(/^[_-]+/, '') || 'my_strategy'; });
  field('f-name', (v, s) => { s.name = v.trim() || 'point'; });
  field('f-x', (v, s) => { s.x = number(v, 0, 3000, mm(s.x)) / 1000; });
  field('f-y', (v, s) => { s.y = number(v, 0, 2000, mm(s.y)) / 1000; });
  field('f-yaw', (v, s) => { s.yaw = number(v, -180, 180, s.yaw); });
  field('f-backward', (v, s) => { s.backward = v === '1'; });
  field('f-task', (v, s) => { s.task = v; });
  field('f-speed', (v, s) => { s.speed = +v; });
  field('f-hold', (v, s) => { s.hold = number(v, 0, 20, s.hold); });
  $('f-place').onchange = e => {
    const choice = e.target.value;
    e.target.blur();
    if (choice === '') return drawPlaces();
    const { to } = places()[choice];
    change(() => Object.assign(selected(), { x: +to.x.toFixed(3), y: +to.y.toFixed(3), yaw: to.yaw }));
    if (map.view.zoom > 1) zoom(1);
  };

  $('save').onclick = () => work($('save'), async () => {
    const data = missionData(), name = plan.name;
    let answer = await api('save_mission', { name, mission: data, overwrite: name === plan.opened });
    if (!answer.saved) {
      if (!confirm(`${name}.yaml already exists. Replace it?`)) return;
      answer = await api('save_mission', { name, mission: data, overwrite: true });
    }
    plan.opened = name;
    savedText = answer.saved;
    keep();
    missionsChanged(answer.missions, name);
    draw();
  });
  $('open').onchange = async e => {
    const name = e.target.value;
    e.target.value = '';
    if (!name) return;
    try {
      const { mission, text } = await api('mission?name=' + encodeURIComponent(name));
      remember();
      plan = { ...fromMission(mission), name, opened: name };
      savedText = text;
      problem();
      changed();
    } catch (error) {
      problem(error.message);
    }
  };

  $('f-task').innerHTML = Object.entries(TASKS).map(([value, [text]]) => `<option value="${value}">${text}</option>`).join('');
  try {
    const kept = JSON.parse(localStorage.getItem(STORE));
    if (kept?.steps?.length && setup.starts[kept.team]) plan = kept;
  } catch { }
  if (setup.missions.includes(plan.opened))
    api('mission?name=' + plan.opened).then(({ text }) => { savedText = text; }, () => { }).then(simulate);
  else simulate();

  return {
    draw,
    simulate,
    show(on) {
      shown = on;
      playing = false;
      draw();
    },
    missions(names) {
      $('open').innerHTML = '<option value="">Open a mission</option>' + names.map(n => `<option>${esc(n)}</option>`).join('');
    },
  };
}
