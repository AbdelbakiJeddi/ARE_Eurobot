import { $, INK, api, deg, mm, normalize } from './common.js';

const CAMERA = { x: .117, z: .3285, tilt: 29 * Math.PI / 180, focal: 530, width: 640, height: 480 };
const HALF_LONG = .16, HALF_WIDE = .055, STONE = .11;
const sideways = y => `${Math.abs(mm(y))} mm${mm(y) ? y > 0 ? ' left' : ' right' : ''}`;
const turned = yaw => `${Math.abs(deg(yaw)).toFixed(1)}°${Math.abs(deg(yaw)) < .05 ? '' : yaw > 0 ? ' left' : ' right'}`;
const inside = points => points.every(p => p && p[0] >= 0 && p[0] <= CAMERA.width && p[1] >= 0 && p[1] <= CAMERA.height);
const path = points => points.map(p => p[0].toFixed(0) + ',' + p[1].toFixed(0)).join(' ');

function lens([x, y, yaw]) {
  const ct = Math.cos(CAMERA.tilt), st = Math.sin(CAMERA.tilt), c = Math.cos(yaw), s = Math.sin(yaw);
  return (px, py, pz) => {
    const dx = px - x, dy = py - y, ahead = dx * c + dy * s - CAMERA.x, left = dy * c - dx * s, up = pz - CAMERA.z;
    const depth = ahead * ct - up * st;
    return depth > .04 ? [320 - CAMERA.focal * left / depth, 240 + CAMERA.focal * (-ahead * st - up * ct) / depth, depth] : null;
  };
}

function nearestWall(pose, walls) {
  const [x, y, yaw] = pose, c = Math.cos(yaw), s = Math.sin(yaw), see = lens(pose);
  const seen = walls.flatMap(([wx, wy, wyaw]) => [1, -1].map(side => {
    const fx = wx + side * Math.sin(wyaw) * HALF_WIDE, fy = wy - side * Math.cos(wyaw) * HALF_WIDE;
    const dx = fx - x, dy = fy - y;
    return { face: [fx, fy], x: dx * c + dy * s, y: dy * c - dx * s, yaw: normalize(wyaw + side * Math.PI / 2 - yaw) };
  })).filter(w => Math.abs(w.yaw) < .785 && w.x > .28 && Math.hypot(w.x, w.y) < 1)
    .sort((a, b) => Math.hypot(a.x, a.y) - Math.hypot(b.x, b.y));
  for (const wall of seen) {
    const a = yaw + wall.yaw;
    const tags = [0, 1, 2].map(n => [[.04, .095], [-.04, .095], [-.04, .015], [.04, .015]].map(([e, z]) =>
      see(wall.face[0] - e * Math.sin(a), wall.face[1] + e * Math.cos(a), n * STONE + z))).filter(inside);
    if (tags.length) return { ...wall, stones: tags.length, tags };
  }
  return null;
}

function drawn(pose, walls, floorTags, wall) {
  const see = lens(pose), shapes = [];
  const add = (points, fill, near = 0) => {
    const q = points.map(p => see(...p));
    if (q.every(Boolean) && q.some(p => p[0] > -300 && p[0] < 940 && p[1] > -300 && p[1] < 780))
      shapes.push([Math.max(...q.map(p => p[2])) - near, `<polygon points="${path(q)}" fill="${fill}" stroke="${INK}" stroke-width="2"/>`]);
  };
  for (const [x, y] of floorTags) add([[-.05, -.05], [.05, -.05], [.05, .05], [-.05, .05]].map(([a, b]) => [x + a, y + b, 0]), '#111', -5);
  for (const [x, y, yaw] of walls) {
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const corners = [[HALF_LONG, HALF_WIDE], [-HALF_LONG, HALF_WIDE], [-HALF_LONG, -HALF_WIDE], [HALF_LONG, -HALF_WIDE]].map(([u, v]) => [x + u * c - v * s, y + u * s + v * c]);
    corners.forEach((a, k) => {
      const b = corners[(k + 1) % 4], middle = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
      const toCamera = [pose[0] + CAMERA.x * Math.cos(pose[2]) - middle[0], pose[1] + CAMERA.x * Math.sin(pose[2]) - middle[1]];
      if ((middle[0] - x) * toCamera[0] + (middle[1] - y) * toCamera[1] <= 0) return;
      const long = k % 2 === 0, on = t => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
      for (let n = 0; n < 3; n++) {
        const z = n * STONE;
        add([[...a, z], [...b, z], [...b, z + STONE], [...a, z + STONE]], long ? '#c39a63' : '#a88250');
        if (long) add([[...on(.375), z + .015], [...on(.625), z + .015], [...on(.625), z + .095], [...on(.375), z + .095]], '#111', .001);
      }
    });
  }
  return '<rect width="640" height="480" fill="#6f7f52"/>' + shapes.sort((a, b) => b[0] - a[0]).map(q => q[1]).join('') +
    (wall ? wall.tags.map(t => `<polygon points="${path(t)}" fill="none" stroke="#0f0" stroke-width="3"/>`).join('') : '');
}

export function createCamera(setup, live) {
  let shown = false, log = [], last = '', url = '';

  function write(wall) {
    const rows = [['Stones', wall ? wall.stones : '–'], ['Ahead (x)', wall ? mm(wall.x) + ' mm' : '–'], ['To the side (y)', wall ? sideways(wall.y) : '–'],
      ['Turned (yaw)', wall ? turned(wall.yaw) : '–'], ['Distance', wall ? mm(Math.hypot(wall.x, wall.y)) + ' mm' : '–']];
    $('wall').innerHTML = rows.map(([name, value]) => `<div><dt>${name}</dt><dd>${value}</dd></div>`).join('');
    const line = wall ? `<tr><td>${wall.stones}</td><td>${mm(wall.x)} mm</td><td>${sideways(wall.y)}</td><td>${turned(wall.yaw)}</td></tr>` : '';
    if (line && line !== last) log = [line, ...log].slice(0, 8);
    last = line;
    $('wall-log').innerHTML = log.join('') || '<tr><td colspan="4">No wall measured yet.</td></tr>';
  }

  function simulated() {
    const { sample, mission } = live.now();
    const pose = sample ? sample.slice(3, 6) : setup.starts.yellow;
    const walls = mission?.walls[sample?.[16] ?? 0] || setup.walls.yellow;
    const wall = nearestWall(pose, walls);
    $('camera').innerHTML = drawn(pose, walls, setup.floorTags, wall);
    $('camera-text').textContent = 'Simulated video from the simulated robot. Start a mission on the Live page to see it move. Green: found tags.';
    write(wall);
  }

  async function real() {
    const answer = await fetch('/api/picture').catch(() => null);
    if (answer?.ok) {
      const next = URL.createObjectURL(await answer.blob());
      $('camera').innerHTML = `<image href="${next}" width="640" height="480"/>`;
      if (url) URL.revokeObjectURL(url);
      url = next;
      $('camera-text').textContent = 'Live picture of the robot, with the tags it found.';
    } else {
      $('camera').innerHTML = '<rect width="640" height="480" fill="#15140f"/><text x="320" y="245" font-size="24" font-weight="700" text-anchor="middle" fill="#fff">No picture from the robot</text>';
      $('camera-text').textContent = 'Start the robot with launch_camera:=true.';
    }
    write((await api('wall')).wall);
  }

  async function loop() {
    while (shown) {
      try {
        if (setup.robot === 'simulated') simulated();
        else await real();
      } catch { }
      await new Promise(done => setTimeout(done, 200));
    }
  }

  return {
    draw() { },
    show(on) {
      const begin = on && !shown;
      shown = on;
      if (begin) loop();
    },
  };
}
