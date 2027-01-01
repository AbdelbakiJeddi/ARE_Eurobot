export const $ = id => document.getElementById(id);
export const deg = a => a * 180 / Math.PI;
export const rad = a => a * Math.PI / 180;
export const mm = v => Math.round(v * 1000) || 0;
export const clamp = (v, low, high) => Math.max(low, Math.min(high, v));
export const normalize = a => Math.atan2(Math.sin(a), Math.cos(a));
export const clone = o => JSON.parse(JSON.stringify(o));
export const esc = s => String(s).replace(/[&<>"']/g, c => `&#${c.charCodeAt(0)};`);
export const INK = '#15140f', HOT = '#c40046', YELLOW = '#ffd02b';

let lost = false;

export function problem(text = '') {
  $('problem').textContent = text;
  $('problem').hidden = !text;
}

export async function api(name, data, signal) {
  const options = data === undefined ? { signal } : {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(data), signal,
  };
  let answer;
  try {
    answer = await fetch('/api/' + name, options);
  } catch (error) {
    if (error.name === 'AbortError') throw error;
    lost = true;
    problem('No connection to the page server.');
    throw new Error('No connection');
  }
  if (lost) {
    lost = false;
    problem();
  }
  const body = await answer.json();
  if (!answer.ok) throw new Error(body.error || 'The page server refused this');
  return body;
}

export async function work(button, action) {
  const text = button.textContent;
  button.disabled = true;
  problem();
  try {
    await action();
  } catch (error) {
    problem(error.message);
  } finally {
    button.disabled = false;
    if (button.textContent === 'Busy') button.textContent = text;
  }
}

export function choices(id, name, list, current, changed) {
  $(id).insertAdjacentHTML('beforeend', list.map(([value, text]) =>
    `<div class="choice"><input type="radio" name="${name}" value="${value}" aria-label="${text}"${value === current ? ' checked' : ''}><span>${text}</span></div>`).join(''));
  $(id).addEventListener('change', e => changed(e.target.value));
}

export function setField(id, value) {
  if (document.activeElement !== $(id)) $(id).value = value;
}

export function changedTable(rows) {
  return rows.length
    ? `<table><tbody>${rows.map(([name, before, now]) => `<tr><td>${name}</td><td>${before}</td><td><b>${now}</b></td></tr>`).join('')}</tbody></table>`
    : '<p>None.</p>';
}

export function chart(id, height, series, o) {
  const svg = $(id), width = Math.max(290, svg.clientWidth);
  const left = 46, right = width - 24, top = 26, bottom = height - 26;
  const px = x => left + (x - o.x0) / (o.x1 - o.x0) * (right - left);
  const py = y => bottom - (y - o.y0) / (o.y1 - o.y0) * (bottom - top);
  const rows = o.ys.map(y =>
    `<line x1="${left}" x2="${right}" y1="${py(y)}" y2="${py(y)}" stroke="var(--line)"/><text x="${left - 7}" y="${py(y) + 5}" font-size="13" text-anchor="end" fill="var(--soft)">${y}</text>`);
  const columns = o.xs.map(x =>
    `<text x="${px(x)}" y="${height - 6}" font-size="13" text-anchor="middle" fill="var(--soft)">${o.unit ? x + ' ' + o.unit : x}</text>`);
  const lines = series.map(s =>
    `<polyline fill="none" stroke="${s.color}" stroke-width="${s.width || 3}"${s.dash ? ` stroke-dasharray="${s.dash}"` : ''} points="${s.points.map(p => px(p[0]).toFixed(1) + ',' + py(p[1]).toFixed(1)).join(' ')}"/>`);
  const dots = (o.dots || []).map(p => `<circle cx="${px(p[0])}" cy="${py(p[1])}" r="6" fill="var(--real)"/>`);
  let x = left;
  const names = series.filter(s => s.name).map(s => {
    const text = `<text x="${x}" y="15" font-size="14" font-weight="700" fill="${s.color}">${s.name}</text>`;
    x += s.name.length * 7.6 + 18;
    return text;
  });
  svg.setAttribute('viewBox', `0 0 ${width} ${height}`);
  svg.innerHTML = `<defs><clipPath id="${id}-clip"><rect x="${left}" y="${top - 4}" width="${right - left}" height="${bottom - top + 8}"/></clipPath></defs>${rows.join('')}${columns.join('')}<g clip-path="url(#${id}-clip)">${lines.join('')}${dots.join('')}</g>${names.join('')}`;
}

export function ticks(low, high) {
  const rough = (high - low) / 4, power = 10 ** Math.floor(Math.log10(rough));
  const step = [1, 2, 5, 10].find(k => k * power >= rough) * power, out = [];
  for (let y = Math.ceil(low / step - 1e-9) * step; y <= high + 1e-9; y += step) out.push(+y.toFixed(4) || 0);
  return out;
}

export function compareChart(id, { wanted = [], real = [], before = [], least = 1, span = 1, height = 190, fromZero = false }) {
  const all = [...wanted, ...real, ...before].filter(p => p[1] !== null);
  if (!all.length) {
    $(id).innerHTML = '';
    return;
  }
  const values = all.map(p => p[1]), times = all.map(p => p[0]);
  const low = Math.min(...values), high = Math.max(...values), middle = (low + high) / 2;
  const size = Math.max(high - low, least);
  const y0 = fromZero ? -.02 * size : middle - size * .56;
  const y1 = fromZero ? Math.max(high, least) * 1.1 : middle + size * .56;
  const x0 = Math.min(...times), x1 = Math.max(...times, x0 + span);
  const seen = points => points.filter(p => p[1] !== null);
  chart(id, height, [
    ...before.length ? [{ name: 'before', color: 'var(--soft)', width: 2, points: before }] : [],
    { name: 'real', color: 'var(--real)', points: real },
    ...seen(wanted).length ? [{ name: 'wanted', color: 'var(--ink)', width: 1.8, dash: '6 4', points: seen(wanted) }] : [],
  ], { x0, x1, y0, y1, ys: ticks(y0, y1), xs: ticks(x0, x1), unit: 's' });
}

export function download(name, text, type = 'text/plain') {
  const link = document.createElement('a');
  link.href = URL.createObjectURL(new Blob([text], { type }));
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
}
