import { HOT, INK, YELLOW, clamp, deg, rad } from './common.js';

const X = v => v * 1000, Y = v => 2000 - v * 1000;
const at = (x, y, yaw) => `translate(${X(x).toFixed(1)} ${Y(y).toFixed(1)}) rotate(${(-deg(yaw)).toFixed(2)})`;
const local = polygon => polygon.map(([x, y]) => `${x * 1000},${-y * 1000}`).join(' ');
const wallShape = [[.16, .055], [-.16, .055], [-.16, -.055], [.16, -.055]];
const STILL = ['zones', 'grid', 'sweep', 'names', 'walls', 'plan', 'ghost'];
const MOVING = ['trail', 'robot', 'wanted', 'points'];

export function createMap(svg, setup) {
  const view = { x: 0, y: 0, zoom: 1 };
  const back = svg.previousElementSibling, shown = {};
  const groups = names => names.map(name => `<g data-layer="${name}"${name === 'points' ? '' : ' pointer-events="none"'}></g>`).join('');
  back.innerHTML = '<image href="arena.jpg" width="3000" height="2000" preserveAspectRatio="none"/>' + groups(STILL);
  svg.innerHTML = groups(MOVING);
  const layer = Object.fromEntries([...STILL, ...MOVING].map(name => [name, svg.parentElement.querySelector(`[data-layer=${name}]`)]));
  const put = (name, html) => { if (shown[name] !== html) layer[name].innerHTML = shown[name] = html; };
  const unit = () => 3000 / view.zoom / (svg.clientWidth || 900);

  const castles = [...setup.castles, ...setup.castles.map(([x, y, d]) => [3 - x, y, 180 - d])];
  const towers = [[.5, .4], [.5, 1.6], [.85, .75], [.85, 1.25]].flatMap(([x, y]) => [[x, y], [3 - x, y]]);
  const zones = castles.map(([x, y, d]) => `<rect x="-100" y="-200" width="200" height="400" transform="${at(x, y, rad(d))}"/>`).join('') +
    towers.map(([x, y]) => `<circle cx="${X(x)}" cy="${Y(y)}" r="100"/>`).join('');

  function showView() {
    const width = 3000 / view.zoom, height = 2000 / view.zoom, u = unit();
    view.x = clamp(view.x, 0, 3000 - width);
    view.y = clamp(view.y, 0, 2000 - height);
    for (const part of [back, svg]) part.setAttribute('viewBox', `${view.x} ${view.y} ${width} ${height}`);
    svg.style.touchAction = view.zoom > 1 ? 'none' : '';
    let lines = '';
    if (view.zoom >= 4) {
      const gap = view.zoom >= 8 ? 10 : 50;
      for (let x = Math.ceil(view.x / gap) * gap; x <= view.x + width; x += gap)
        lines += `<path d="M${x} ${view.y}v${height}" stroke-width="${(x % 100 ? .5 : 1.6) * u}"/>`;
      for (let y = Math.ceil(view.y / gap) * gap; y <= view.y + height; y += gap)
        lines += `<path d="M${view.x} ${y}h${width}" stroke-width="${(y % 100 ? .5 : 1.6) * u}"/>`;
    }
    put('grid', `<g stroke="#fff" opacity=".55">${lines}</g>`);
    put('zones', view.zoom > 1 ? `<g fill="none" stroke="${YELLOW}" stroke-width="${1.5 * u}">${zones}</g>` : '');
  }

  function zoomTo(zoom, x, y) {
    view.zoom = clamp(zoom, 1, 16);
    view.x = X(x) - 1500 / view.zoom;
    view.y = Y(y) - 1000 / view.zoom;
    showView();
  }

  function point(event) {
    const p = new DOMPoint(event.clientX, event.clientY).matrixTransform(svg.getScreenCTM().inverse());
    return [p.x / 1000, 2 - p.y / 1000];
  }

  const part = (polygon, fill, width = 5) =>
    `<polygon points="${local(polygon)}" fill="${fill}" stroke="${INK}" stroke-width="${Math.min(width, 1.8 * unit())}"/>`;

  function robot(pose, loaded) {
    const { body, arms, load } = setup.shape;
    layer.robot.setAttribute('transform', at(...pose));
    put('robot', (loaded ? arms.map(p => part(p, '#5c5a52', 3)).join('') + part(load, '#c39a63') : '') +
      part(body[1], '#8d8a80') + part(body[2], '#5c5a52') + part(body[3], '#8d8a80', 3) + part(body[0], '#fff', 6) +
      `<rect x="-33" y="-142" width="66" height="24" fill="${INK}"/><rect x="-33" y="118" width="66" height="24" fill="${INK}"/><path d="M50-42L108 0 50 42Z" fill="${HOT}"/>`);
  }

  const outline = loaded => [...setup.shape.body, ...loaded ? [...setup.shape.arms, setup.shape.load] : []];

  function dashed(name, pose, loaded, fill = 'none') {
    const u = unit();
    put(name, pose ? `<g transform="${at(...pose)}" fill="${fill}" fill-opacity=".28" stroke="${INK}" stroke-width="${1.8 * u}" stroke-dasharray="${5 * u} ${3.5 * u}">${outline(loaded).map(p => `<polygon points="${local(p)}"/>`).join('')}</g>` : '');
  }

  function walls(list, hit = '') {
    const u = unit();
    put('walls', list.map(([x, y, yaw, tag, placed]) => {
      const fill = placed ? '#ffe9b0' : '#c39a63';
      return `<polygon points="${local(wallShape)}" transform="${at(x, y, yaw)}" fill="${tag === hit ? HOT : fill}" stroke="${INK}" stroke-width="6"/><text x="${X(x)}" y="${Y(y) + 5.5 * u}" font-size="${16 * u}" font-weight="800" text-anchor="middle" fill="${INK}" stroke="${fill}" stroke-width="${4 * u}" paint-order="stroke" stroke-linejoin="round">${tag}</text>`;
    }).join(''));
  }

  function trail(points) {
    put('trail', `<polyline fill="none" stroke="${HOT}" stroke-width="12" stroke-linejoin="round" points="${points.map(([x, y]) => X(x).toFixed(0) + ',' + Y(y).toFixed(0)).join(' ')}"/>`);
  }

  function sweep(frames) {
    let path = '', before = [];
    for (let i = 0; i < frames.length; i += 4) {
      const [, x, y, yaw, , , loaded] = frames[i], c = Math.cos(yaw), s = Math.sin(yaw), pose = [x, y, yaw, loaded];
      if (pose.every((value, n) => value === before[n])) continue;
      before = pose;
      for (const polygon of outline(loaded))
        path += 'M' + polygon.map(([u, v]) => `${X(x + u * c - v * s).toFixed(0)} ${Y(y + u * s + v * c).toFixed(0)}`).join('L') + 'Z';
    }
    put('sweep', `<path d="${path}" fill="#fff" opacity=".38"/>`);
  }

  const line = (a, b, color, width, dash = '') =>
    `<line x1="${X(a[0])}" y1="${Y(a[1])}" x2="${X(b[0])}" y2="${Y(b[1])}" stroke="${color}" stroke-width="${width * unit()}"${dash}/>`;

  function label(text, x, y, fill) {
    const u = unit();
    return `<rect x="${X(x) - 14 * u}" y="${Y(y) - 11 * u}" width="${28 * u}" height="${22 * u}" fill="${fill}" stroke="${INK}" stroke-width="${2 * u}"/><text x="${X(x)}" y="${Y(y) + 5.5 * u}" font-size="${15 * u}" font-weight="800" text-anchor="middle" fill="${INK}">${text}</text>`;
  }

  return { svg, layer, put, view, unit, X, Y, showView, zoomTo, point, robot, dashed, walls, trail, sweep, line, label };
}
