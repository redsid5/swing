// The moving 3D robots. Each one draws on its own canvas, and only while it is on screen.
import * as T from './three.js?v=6';
import { motion } from './motion.js?v=6';

const loader = new T.GLTFLoader();
const files = {};
const load = (name) => (files[name] ??= loader.loadAsync(new URL(`./${name}.glb?v=1`, import.meta.url).href).then((g) => g.scene));
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const ease = (t) => t * t * (3 - 2 * t);
const turn = (from, to, k) => from + (((to - from + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI) * k;

export class Stage {
  constructor(canvas, camera, { shadow = 0 } = {}) {
    this.canvas = canvas;
    this.camera = camera;
    this.scene = new T.Scene();
    this.renderer = new T.WebGLRenderer({ canvas, alpha: true, antialias: true });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
    this.slow = 0;
    this.light();
    const sun = new T.DirectionalLight(0xffffff, 2);
    sun.position.set(-3, 7, 5);
    this.scene.add(sun);
    if (shadow) {
      this.renderer.shadowMap.enabled = true;
      this.renderer.shadowMap.type = T.PCFShadowMap;
      sun.castShadow = true;
      sun.shadow.mapSize.set(1024, 1024);
      Object.assign(sun.shadow.camera, { left: -5, right: 5, top: 5, bottom: -5, far: 20 });
      sun.shadow.radius = 5;
      const floor = new T.Mesh(new T.PlaneGeometry(40, 40), new T.ShadowMaterial({ opacity: shadow }));
      floor.rotation.x = -Math.PI / 2;
      floor.receiveShadow = true;
      this.scene.add(floor);
    }
    this.visible = false;
    new ResizeObserver(() => this.resize()).observe(canvas.parentElement);
    new IntersectionObserver((seen) => { this.visible = seen[seen.length - 1].isIntersecting; this.wake(); }, { rootMargin: '80px' }).observe(canvas);
    motion.onchange(() => this.wake());
    // Phones take the graphics chip away when memory is short. Show the still picture, then start again.
    canvas.addEventListener('webglcontextlost', (e) => { e.preventDefault(); this.lost = true; this.ready(false); });
    canvas.addEventListener('webglcontextrestored', () => { this.light(); this.lost = false; this.resize(); this.ready(true); this.wake(); });
  }

  light() {
    const room = new T.PMREMGenerator(this.renderer);
    this.scene.environment = room.fromScene(new T.RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.75;
    room.dispose();
  }

  /** The still picture stays up until there is something moving to replace it. */
  ready(on) { this.canvas.parentElement.parentElement.classList.toggle('live', on); }

  resize() {
    const { clientWidth: w, clientHeight: h } = this.canvas.parentElement;
    if (!w || !h) return;
    this.w = w; this.h = h;
    this.renderer.setSize(w, h, false);
    this.onresize?.(w, h);
    if (this.camera.isPerspectiveCamera) this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.draw(0);
  }

  start(update) {
    this.update = update;
    this.resize();
    this.ready(true);
    this.wake();
  }

  draw(dt) {
    if (!this.update || this.lost) return;
    this.update(dt);
    this.renderer.render(this.scene, this.camera);
    this.renderer.getContext().flush(); // without this, Chrome on Intel graphics stalls for half a second at a time
  }

  /** On a computer that can't keep up, trade a little sharpness for smooth motion. */
  // Phones saving battery run at 30 a second on purpose, so that doesn't count as slow.
  pace(ms) {
    if (ms > 200) return; // coming back from another tab, not a slow frame
    this.slow = clamp(this.slow + (ms > 40 ? 1 : -1), 0, 40);
    const ratio = this.renderer.getPixelRatio();
    if (this.slow < 40 || ratio <= 0.8) return;
    this.slow = 0;
    this.renderer.setPixelRatio(Math.max(0.8, ratio * 0.8));
    this.resize();
  }

  wake() {
    if (this.running || !this.visible || !this.update || this.lost) return;
    if (motion.paused) return this.draw(0);
    this.running = true;
    let last = performance.now();
    const tick = (now) => {
      if (!this.visible || this.lost || motion.paused) { this.running = false; return; }
      this.draw(clamp((now - last) / 1000, 0, 0.05)); // the first frame can be stamped before `last`
      this.pace(now - last);
      last = now;
      requestAnimationFrame(tick);
    };
    requestAnimationFrame(tick);
  }
}

async function part(stage, name) {
  const model = (await load(name)).clone(true);
  model.traverse((o) => {
    if (!o.isMesh) return;
    o.castShadow = o.receiveShadow = true;
    const { color, roughness, metalness } = o.material; // the plain material is much cheaper to draw
    if (o.material.isMeshPhysicalMaterial) o.material = new T.MeshStandardMaterial({ color, roughness, metalness });
  });
  stage.scene.add(model);
  return model;
}

const UPPER = 1.5, FORE = 1.38, HAND = 0.72, SHOULDER = 1.1;

/** Six joints, two links. `reach` turns a point in space into joint angles. */
class Arm {
  constructor(model) {
    this.model = model;
    const get = (n) => model.getObjectByName(n);
    [this.turret, this.upper, this.fore, this.wrist, this.grip, this.a, this.b] =
      ['turret', 'upper', 'fore', 'wrist', 'grip', 'fingerA', 'fingerB'].map(get);
    this.grip.rotation.set(Math.PI / 2, 0, 0);
    this.open = 1;
  }

  /** x, y: where the fingertips go, in the arm's own plane. angle: where the hand points. */
  reach(x, y, angle, elbow) {
    const A = UPPER, B = FORE;
    const wx = x - HAND * Math.cos(angle), wy = y - SHOULDER - HAND * Math.sin(angle);
    const d = clamp(Math.hypot(wx, wy), Math.abs(A - B) + 0.05, A + B - 0.01);
    const to = Math.atan2(wy, wx);
    const one = to + elbow * Math.acos(clamp((A * A + d * d - B * B) / (2 * A * d), -1, 1));
    const ex = A * Math.cos(one), ey = A * Math.sin(one);
    const two = Math.atan2(d * Math.sin(to) - ey, d * Math.cos(to) - ex);
    this.upper.rotation.set(0, 0, one);
    this.fore.rotation.set(0, 0, two - one);
    this.wrist.rotation.set(0, 0, angle - two);
    this.a.position.z = -(this.b.position.z = -0.05 * this.open);
  }
}

/**
 * The hero. The arm lifts parts off the SWING lettering and puts them back. The letters are
 * flat and the arm is 3D, so targets are turned from screen points into points on the arm's plane.
 */
export async function hero(canvas, letters) {
  const BASE = 337; // the arm stands behind the G
  const camera = new T.OrthographicCamera(-1, 1, 1, -1, 0.1, 60);
  const stage = new Stage(canvas, camera);
  const arm = new Arm(await part(stage, 'arm'));
  const frame = canvas.parentElement;
  const ray = new T.Raycaster(), plane = new T.Plane(new T.Vector3(0, 0, 1), 0), hit = new T.Vector3();
  camera.position.set(-4, 3.2, 14);
  camera.lookAt(0, 0, 0);
  let box = { x: 0, y: 0, k: 1 };

  const world = (px, py) => {
    ray.setFromCamera({ x: (px / stage.w) * 2 - 1, y: 1 - (py / stage.h) * 2 }, camera);
    return ray.ray.intersectPlane(plane, hit);
  };
  stage.onresize = (w, h) => {
    const s = frame.getBoundingClientRect(), r = letters.getBoundingClientRect();
    box = { x: r.left - s.left, y: r.top - s.top, k: r.width / 346 };
    const unit = r.width / 1360 * 300;
    Object.assign(camera, { left: -w / 2 / unit, right: w / 2 / unit, top: h / 2 / unit, bottom: -h / 2 / unit });
    camera.updateProjectionMatrix();
    camera.updateMatrixWorld();
    const base = world(box.x + BASE * box.k, box.y + 122 * box.k);
    arm.model.position.set(base.x, base.y, 0);
  };

  // Where the hand holds each part, in the lettering's own units
  const parts = { i: [192, 0], n: [244, 0], w: [159, 0] };
  for (const [name, at] of Object.entries(parts)) at.el = letters.querySelector(`[data-part="${name}"]`);
  const DEPTH = 13;
  // The hand has to stay within reach of the shoulder (all in lettering units)
  const within = (x, y) => {
    const dx = x - BASE, dy = y - 93, far = Math.hypot(dx, dy) / 205;
    return far > 1 ? [BASE + dx / far, 93 + dy / far] : [x, y];
  };
  const tip = { x: 214, y: -40, a: -1.75, vx: 0, vy: 0, va: 0 };
  let held = null, step = 0, wait = 0, pointer = null, seen = -1e9, clock = 0;

  frame.closest('header').addEventListener('pointermove', (e) => {
    const s = frame.getBoundingClientRect();
    pointer = [(e.clientX - s.left - box.x) / box.k, (e.clientY - s.top - box.y) / box.k];
    if (pointer[0] > 140 && pointer[1] < 30) seen = clock;
  });

  const job = (name, dx, dy, lean) => {
    const [x, y] = parts[name], down = y + DEPTH;
    return [
      { x, y: down - 46, a: -1.62 },
      { x, y: down, a: -1.57, slow: 1 },
      { grab: name, wait: 0.18 },
      { x, y: down - 40, a: -1.57 },
      { x: x + dx, y: down + dy, a: -1.57 + lean, wait: 0.35, play: 1 },
      { x, y: down - 30, a: -1.57 },
      { x, y: down, a: -1.57, slow: 1 },
      { drop: name, wait: 0.2 },
      { x: x + 10, y: down - 42, a: -1.7, wait: 0.5 },
    ];
  };
  const steps = [...job('i', 26, -62, 0.42), ...job('n', -14, -60, -0.38), ...job('i', -22, -56, -0.5), ...job('w', 34, -52, 0.3)];
  held = 'i'; step = 4;

  const pull = (key, target, dt, stiff) => {
    const v = 'v' + key;
    tip[v] += ((target - tip[key]) * stiff - tip[v] * 2 * Math.sqrt(stiff)) * dt;
    tip[key] += tip[v] * dt;
  };
  const place = (name) => {
    const p = parts[name], on = held === name;
    p.el.style.transform = on
      ? `translate(${(tip.x - p[0]) * box.k}px, ${(tip.y - DEPTH - p[1]) * box.k}px) rotate(${-tip.a - Math.PI / 2}rad)`
      : '';
  };

  stage.start((dt) => {
    clock += dt;
    const s = steps[step];
    if (s.x !== undefined) {
      let { x, y, a } = s;
      const playing = s.play && pointer && clock - seen < 1.6;
      if (playing) { x = clamp(pointer[0], 150, 316); y = clamp(pointer[1] + DEPTH, -96, -22); a = -1.57 + clamp((x - 225) / 160, -0.5, 0.5); }
      [x, y] = within(x, y);
      const stiff = s.slow ? 70 : playing ? 60 : 34;
      pull('x', x, dt, stiff); pull('y', y, dt, stiff); pull('a', a, dt, stiff);
      if (!playing && Math.hypot(tip.x - x, tip.y - y) < 1.2 && Math.abs(tip.a - a) < 0.05) wait += dt;
      else wait = 0;
      if (wait > (s.wait ?? 0)) { step = (step + 1) % steps.length; wait = 0; }
    } else {
      if (s.grab) held = s.grab;
      if (s.drop) held = null;
      wait += dt;
      if (wait > s.wait) { step = (step + 1) % steps.length; wait = 0; }
    }
    arm.open += ((held ? 0 : 1) - arm.open) * Math.min(1, dt * 14);
    Object.keys(parts).forEach(place);
    const p = world(box.x + tip.x * box.k, box.y + tip.y * box.k);
    arm.reach(p.x - arm.model.position.x, p.y - arm.model.position.y, tip.a, -1);
  });
}

function view(canvas, from, at, width, shadow, up = 0.06) {
  const camera = new T.PerspectiveCamera(26, 1, 0.1, 80);
  const stage = new Stage(canvas, camera, { shadow });
  const dir = new T.Vector3(...from).normalize();
  stage.onresize = (w, h) => { // always fit `width` across, however narrow the tile is
    const far = Math.max(width / 2 / (w / h), width / 3.1) / Math.tan(13 * Math.PI / 180);
    camera.position.copy(dir).multiplyScalar(far).add(new T.Vector3(...at));
    camera.lookAt(...at);
    camera.setViewOffset(w, h, 0, h * up, w, h); // leave room for the words underneath
  };
  return stage;
}

const flat = (color) => new T.MeshBasicMaterial({ color });
const dots = (stage, spots, size, color) => {
  const mesh = new T.InstancedMesh(new T.BoxGeometry(size, 0.02, size), flat(0xffffff), spots.length);
  const m = new T.Matrix4(), c = new T.Color(color);
  spots.forEach(([x, z], i) => { mesh.setMatrixAt(i, m.makeTranslation(x, 0.01, z)); mesh.setColorAt(i, c); });
  mesh.frustumCulled = false;
  stage.scene.add(mesh);
  return mesh;
};

/** Flies a survey over a field of stops, leaning into every turn. */
export async function drone(canvas) {
  const stage = view(canvas, [0.35, 0.62, 1], [0, 0.75, 0], 8.4, 0.28);
  const body = await part(stage, 'drone');
  const rotors = [0, 1, 2, 3].map((i) => body.getObjectByName('prop' + i));
  const eye = body.getObjectByName('gimbal');
  const rows = [-1.5, -0.5, 0.5, 1.5], spots = [];
  rows.forEach((z, r) => { for (let i = 0; i < 7; i++) spots.push([(r % 2 ? 1 : -1) * (i - 3) * 0.8, z]); });
  const marks = dots(stage, spots, 0.13, '#F4F0E4');
  const path = new T.CatmullRomCurve3(spots.filter((_, i) => i % 7 !== 3).map(([x, z]) => new T.Vector3(x, 0, z)), true, 'catmullrom', 0.6);
  const hot = new T.Color('#FF4D12'), cold = new T.Color('#F4F0E4'), mix = new T.Color();
  const heat = spots.map(() => 0);
  const v = new T.Vector3(), last = new T.Vector3(), lean = new T.Vector3();
  let t = 0, time = 0, facing = 0;
  stage.start((dt) => {
    time += dt; t = (t + dt / 17) % 1;
    const p = path.getPointAt(t), q = path.getPointAt((t + 0.012) % 1);
    v.subVectors(q, p).multiplyScalar(1 / 0.2);
    if (dt) { lean.lerp(last.subVectors(v, last).multiplyScalar(0.9).add(v.clone().multiplyScalar(0.09)), Math.min(1, dt * 5)); last.copy(v); }
    facing = turn(facing, Math.atan2(v.x, v.z), Math.min(1, dt * 2.2));
    body.position.set(p.x, 1.35 + Math.sin(time * 1.7) * 0.05, p.z);
    body.rotation.set(0, 0, 0);
    body.rotateOnWorldAxis(new T.Vector3(0, 1, 0), facing);
    body.rotateOnWorldAxis(new T.Vector3(1, 0, 0), clamp(lean.z, -0.35, 0.35));
    body.rotateOnWorldAxis(new T.Vector3(0, 0, 1), clamp(-lean.x, -0.35, 0.35));
    rotors.forEach((r, i) => { r.rotation.y += dt * (i === 0 || i === 3 ? 34 : -34); });
    eye.rotation.x = 0.5 + Math.sin(time * 0.9) * 0.25;
    spots.forEach(([x, z], i) => {
      heat[i] = Math.hypot(x - p.x, z - p.z) < 0.3 ? 1 : Math.max(0, heat[i] - dt / 7);
      marks.setColorAt(i, mix.copy(cold).lerp(hot, Math.min(1, heat[i] * 2.5)));
    });
    marks.instanceColor.needsUpdate = true;
  });
}

/** Loads a crate, drives it over, unloads, reverses for the next one. */
export async function mobile(canvas) {
  const stage = view(canvas, [-0.62, 0.7, 1], [0, 0.55, 0], 4.6, 0.25, 0.03);
  const line = new T.Group();
  line.rotation.y = -0.25;
  stage.scene.add(line);
  const body = await part(stage, 'amr');
  const crate = body.getObjectByName('tote');
  body.rotation.y = Math.PI / 2;
  line.add(body);
  const deck = crate.position.y;
  line.add(crate);
  crate.rotation.y = Math.PI / 2;
  for (const side of [-1, 1]) {
    const table = new T.Mesh(new T.BoxGeometry(1.5, 0.56, 1), new T.MeshStandardMaterial({ color: '#0E0E0E', roughness: 0.6 }));
    table.position.set(side * 2.5, 0.28, 0);
    table.castShadow = true;
    line.add(table);
  }
  const A = -0.78, B = 0.78, TIMES = [1.1, 2, 1.1, 2.2];
  let t = 1.6;
  stage.start((dt) => {
    t = (t + dt) % TIMES.reduce((a, b) => a + b);
    let k = 0, left = t;
    while (k < 3 && left > TIMES[k]) left -= TIMES[k++];
    const e = ease(left / TIMES[k]);
    const x = [A, A + (B - A) * e, B, B + (A - B) * e][k];
    body.position.x = x;
    crate.position.set([-2.5 + (A + 2.5) * e, x, B + (2.5 - B) * e, left < 1.1 ? 2.5 + ease(left / 1.1) * 2.6 : -5.1 + ease((left - 1.1) / 1.1) * 2.6][k], deck, 0);
    body.rotation.z = k % 2 ? Math.sin(Math.PI * 2 * left / TIMES[k]) * 0.012 : 0;
  });
}

/** Sweeps a floor. The dust is really gone until it settles again. */
export async function cleaner(canvas) {
  const stage = view(canvas, [0.25, 1, 1], [0, 0, 0], 5.6, 0.25, 0.02);
  const body = await part(stage, 'cleaner');
  body.scale.setScalar(0.92);
  const brushes = [body.getObjectByName('brushA'), body.getObjectByName('brushB')];
  const spots = [];
  for (let i = 0; i < 17; i++) for (let j = 0; j < 13; j++) spots.push([(i - 8) * 0.29 + Math.sin(i * 7 + j * 13) * 0.08, (j - 6) * 0.29 + Math.cos(i * 11 + j * 5) * 0.08]);
  const dust = dots(stage, spots, 0.05, '#0E0E0E'), m = new T.Matrix4(), size = spots.map(() => 1);
  const stops = [[-1.6, -1.25], [1.6, -1.25], [1.6, -0.4], [-1.6, -0.4], [-1.6, 0.45], [1.6, 0.45], [1.6, 1.25], [-1.6, 1.25]];
  let at = 1, x = -1.2, z = -1.25, facing = Math.PI / 2;
  stage.start((dt) => {
    const [gx, gz] = stops[at], d = Math.hypot(gx - x, gz - z), want = Math.atan2(gx - x, gz - z);
    const off = Math.abs(turn(0, want - facing, 1));
    facing += clamp(turn(0, want - facing, 1), -dt * 3.2, dt * 3.2);
    if (off < 0.12) { const go = Math.min(d, dt * 0.95); x += (gx - x) / (d || 1) * go; z += (gz - z) / (d || 1) * go; }
    if (d < 0.02) at = (at + 1) % stops.length;
    body.position.set(x, 0, z);
    body.rotation.y = facing;
    brushes.forEach((b, i) => { b.rotation.y += dt * (i ? 9 : -9); });
    spots.forEach(([sx, sz], i) => {
      size[i] = Math.hypot(sx - x, sz - z) < 0.56 ? 0.001 : Math.min(1, size[i] + dt / 14);
      const s = size[i] < 0.45 ? 0.001 : (size[i] - 0.45) / 0.55;
      dust.setMatrixAt(i, m.makeScale(s || 0.001, 1, s || 0.001).setPosition(sx, 0.01, sz));
    });
    dust.instanceMatrix.needsUpdate = true;
  });
}

/** Moves three blocks from one stack to another and back. */
export async function stacker(canvas) {
  const stage = view(canvas, [0.12, 0.34, 1], [0.1, 1.42, 0], 6.2, 0, 0.1);
  const arm = new Arm(await part(stage, 'arm'));
  const size = 0.36, piles = [[1.75, 0.75], [-1.75, 0.75]];
  const blocks = ['#1A3DFF', '#FF4D12', '#86E01E'].map((c, i) => {
    const b = new T.Mesh(new T.BoxGeometry(size, size, size), new T.MeshStandardMaterial({ color: c, roughness: 0.45 }));
    b.position.set(piles[0][0], size * (i + 0.5), piles[0][1]);
    stage.scene.add(b);
    return b;
  });
  const steps = [];
  for (const [from, to, list] of [[0, 1, [2, 1, 0]], [1, 0, [2, 1, 0].map((i) => 2 - i)]]) {
    list.forEach((block, n) => {
      const low = size * (2 - n + 0.62), high = size * (n + 0.62), [a, b] = [piles[from], piles[to]];
      steps.push([a[0], low + 0.7, a[1]], [a[0], low, a[1], 1], { grab: block }, [a[0], low + 0.8, a[1]], [0, 1.9, 1.7], [b[0], high + 0.7, b[1]], [b[0], high, b[1], 1], { drop: [b[0], size * (n + 0.5), b[1]] }, [b[0], high + 0.7, b[1]]);
    });
  }
  const tip = new T.Vector3(1.2, 1.8, 1), speed = new T.Vector3(), goal = new T.Vector3();
  let step = 0, held = null, wait = 0;
  stage.start((dt) => {
    const s = steps[step];
    if (Array.isArray(s)) {
      goal.set(s[0], s[1], s[2]);
      const k = s[3] ? 80 : 42;
      speed.addScaledVector(goal.clone().sub(tip), k * dt).multiplyScalar(Math.exp(-2 * Math.sqrt(k) * dt));
      tip.addScaledVector(speed, dt);
      if (tip.distanceTo(goal) < (s[3] ? 0.02 : 0.14)) step = (step + 1) % steps.length;
    } else {
      if (s.grab !== undefined) held = blocks[s.grab];
      else if (held) { held.position.set(...s.drop); held.rotation.y = 0; held = null; }
      wait += dt;
      if (wait > 0.16) { wait = 0; step = (step + 1) % steps.length; }
    }
    const yaw = Math.atan2(-tip.z, tip.x);
    arm.turret.rotation.y = yaw;
    arm.open += ((held ? 0.2 : 1) - arm.open) * Math.min(1, dt * 14);
    arm.reach(Math.hypot(tip.x, tip.z), tip.y, -Math.PI / 2, 1);
    if (held) { held.position.set(tip.x, tip.y - size * 0.12, tip.z); held.rotation.y = yaw; }
  });
}
