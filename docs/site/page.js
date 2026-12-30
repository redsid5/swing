import { motion } from './motion.js?v=7';

const $ = (id) => document.getElementById(id);

// ---- Break a part. The same jobs, abilities and parts as src/swing/jobs.py ----
const JOBS = [
  ['Inspection', [
    ['imaging', 'see what it is there to look at', ['rgb_camera', 'thermal_camera'], true],
    ['zoom', 'read detail from a safe distance', ['zoom_camera'], false]]],
  ['Security', [
    ['imaging', 'notice what changed', ['thermal_camera', 'rgb_camera'], true],
    ['light', 'see and be seen at night', ['spotlight'], false]]],
  ['Floor cleaning', [
    ['ranging', 'notice what is in the way', ['lidar', 'depth_camera'], true],
    ['cleaning', 'do the cleaning', ['vacuum', 'mop'], true],
    ['imaging', 'tell a sock from a spill', ['rgb_camera'], false]]],
  ['Transport', [
    ['ranging', 'notice what is in the way', ['lidar', 'depth_camera'], true],
    ['load', 'pick up a load', ['conveyor', 'lift'], true],
    ['unload', 'set it down', ['conveyor', 'lift'], true]]],
];
const INK = '#0E0E0E', OFF = '#F4F0E4', ORANGE = '#FF4D12';
let job = 0, broken = new Set();

const cap = (s) => s[0].toUpperCase() + s.slice(1);
const nice = (s) => cap(s).replaceAll('_', ' ').replace('Rgb', 'RGB');
const inline = (s) => nice(s).replace(/^[A-Z](?=[a-z])/, (c) => c.toLowerCase());
const el = (tag, props = {}, ...kids) => {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...kids);
  return node;
};

function partButton(name, using, isBackup) {
  const bad = broken.has(name);
  const state = bad ? 'Broken. Press to fix' : using ? 'In use. Press to break' : 'Ready if needed';
  const label = el('b', { textContent: nice(name) });
  const button = el('button', { type: 'button', className: using && isBackup ? 'hop' : '' }, label, el('span', { className: 'st', textContent: state }));
  button.dataset.part = name;
  Object.assign(button.style, { background: using ? ORANGE : bad ? 'transparent' : OFF, color: INK, boxShadow: `inset 0 0 0 3px ${INK}` });
  if (bad) label.style.textDecoration = 'line-through';
  return button;
}

function show(focus) {
  $('jobs').replaceChildren(...JOBS.map(([label], i) => {
    const b = el('button', { type: 'button', textContent: label, onclick: () => { job = i; broken = new Set(); show(['jobs', i]); } });
    b.setAttribute('aria-pressed', i === job);
    return b;
  }));
  let lost = '';
  const notes = [], without = [];
  $('needs').replaceChildren(...JOBS[job][1].map(([ability, why, parts, must], row) => {
    const active = parts.find((p) => !broken.has(p));
    if (!active) must ? (lost ||= ability) : without.push(ability);
    else if (active !== parts[0]) notes.push(`${ability} now uses the ${inline(active)}`);
    const order = [...parts].sort((a, b) => (b === active) - (a === active) || broken.has(a) - broken.has(b));
    const bar = el('div');
    bar.style.cssText = `height:14px;width:100%;background:${active ? INK : 'transparent'}`;
    const link = el('div', { className: 'link' }, bar);
    link.style.cssText = 'display:flex;align-items:center';
    const title = el('strong', { textContent: nice(ability) });
    title.style.cssText = 'font-size:26px;font-weight:850;font-stretch:112%;line-height:1';
    return el('div', { className: 'need' },
      el('div', { className: 'ab' }, title, el('span', { className: 'n', textContent: (must ? 'Needed to ' : 'Extra, to ') + why })),
      link,
      el('div', { className: 'parts' }, ...order.map((p) => {
        const b = partButton(p, p === active, p !== parts[0]);
        b.onclick = () => { broken.has(p) ? broken.delete(p) : broken.add(p); show(['needs', row, p]); };
        return b;
      })));
  }));
  $('verdict').textContent = lost ? `Nothing left can do ${lost}. The robot comes home.`
    : notes.length || without.length ? [...notes, ...without.map((w) => `it carries on without ${w}`), 'the job goes on'].map((s) => `${cap(s)}.`).join(' ')
      : 'Everything works. Press an orange part to break it.';
  if (focus?.[0] === 'jobs') $('jobs').children[focus[1]].focus();
  if (focus?.[0] === 'needs') $('needs').children[focus[1]].querySelector(`[data-part="${focus[2]}"]`).focus();
}
show();

// ---- The simulator run, driven again ----
const path = $('run-path'), bot = $('run-bot'), length = path.getTotalLength();
path.style.strokeDasharray = length;
let along = length, seen = false, before = 0;
const drive = (now) => {
  if (!seen || motion.paused) { before = 0; return; }
  along += before ? Math.max(0, Math.min(0.05, (now - before) / 1000)) * length / 26 : 0;
  before = now;
  if (along > length * 1.06) along = 0;
  put();
  requestAnimationFrame(drive);
};
const put = () => {
  const at = Math.min(along, length), p = path.getPointAtLength(at), q = path.getPointAtLength(Math.max(0, at - 0.15));
  path.style.strokeDashoffset = length - at;
  bot.setAttribute('transform', `translate(${p.x} ${p.y}) rotate(${Math.atan2(p.y - q.y, p.x - q.x) * 57.3})`);
};
put();
const startDrive = () => { if (seen && !motion.paused && !before) { before = performance.now(); requestAnimationFrame(drive); } };
const last = (entries) => entries[entries.length - 1].isIntersecting;
new IntersectionObserver((entries) => { const was = seen; seen = last(entries); if (seen && !was) { if (!motion.paused) along = 0; startDrive(); } }).observe(path.ownerSVGElement);
motion.onchange(startDrive);

// ---- The last wordmark builds itself ----
const end = $('end');
new IntersectionObserver((entries) => end.classList.toggle('away', !last(entries) && !motion.paused), { threshold: 0.25 }).observe(end);

// ---- Pause ----
$('pause').onclick = () => {
  motion.pause(!motion.paused);
  document.documentElement.classList.toggle('paused', motion.paused);
  $('pause').textContent = motion.paused ? 'Play motion' : 'Pause motion';
};

// ---- Robots. Loaded separately, so if 3D fails the still pictures stay and the rest of the page works ----
import('./robots.js?v=7').then((robots) => {
  const run = (name, ...args) => robots[name](...args).catch((e) => console.warn(`${name} stays still:`, e.message));
  run('hero', $('hero'), $('loose'));
  const near = new IntersectionObserver((entries) => entries.forEach((e) => {
    if (!e.isIntersecting) return;
    near.unobserve(e.target);
    run(e.target.dataset.robot, e.target);
  }), { rootMargin: '600px' });
  document.querySelectorAll('[data-robot]').forEach((c) => near.observe(c));
}).catch((e) => console.warn('The robots stay still:', e.message));
