(() => {
  const canvas = document.getElementById('c');
  const ctx = canvas.getContext('2d');
  const HZ = 120, DT = 1 / HZ;
  const END = 2520;
  const WET = 0.85;
  const TURNS = [
    [180, 90, -95], [340, 70, 70], [520, 110, -120], [720, 80, 85],
    [920, 100, -100], [1120, 75, 65], [1320, 130, -130], [1550, 90, 95],
    [1750, 85, -75], [1950, 100, 110], [2150, 70, -80], [2320, 90, 90]
  ];
  function road(s) {
    s = Math.max(0, Math.min(END, s));
    let h = 0, k = 0, elev = 0, g = 0;
    h = 0;
    for (const [d, len, deg] of TURNS) {
      if (s <= d) break;
      const local = Math.min(len, s - d);
      h += ((deg * Math.PI) / 180) * (local / len);
    }
    for (const [d, len, deg] of TURNS) {
      if (s >= d && s <= d + len) {
        const t = (s - d) / len;
        k = ((deg * Math.PI) / 180) / len;
        elev = -Math.abs(deg) * 0.022 * Math.sin(Math.PI * t);
        g = -0.015 * Math.sin(Math.PI * t);
        break;
      }
    }
    elev -= (s / END) * 78.7;
    return { h, k, elev, g, halfWidth: 5.2 };
  }
  function clamp(x, a, b) { return Math.max(a, Math.min(b, x)); }
  function damp(c, t, l, dt) { return c + (t - c) * (1 - Math.exp(-l * dt)); }
  function wrap(a) {
    const t = Math.PI * 2;
    a = ((a % t) + t) % t;
    return a > Math.PI ? a - t : a;
  }
  function smooth(e0, e1, x) {
    const t = clamp((x - e0) / Math.max(1e-6, e1 - e0), 0, 1);
    return t * t * (3 - 2 * t);
  }
  function state() {
    return {
      s: 0, u: 0, dir: 0, yaw: 0, v: 0, rate: 0, slip: 0, lat: 0,
      steer: 0, gas: 0, brake: 0, hand: 0, slide: 0, water: 0,
      hit: 0, finished: false, time: 0, tick: 0, top: 0
    };
  }
  function step(a, input) {
    if (a.finished) return;
    const t = road(a.s);
    const requested = clamp(input.steer, -1, 1);
    const release = Math.abs(requested) < Math.abs(a.steer);
    a.steer = damp(a.steer, requested, release ? 14 : 7.5, DT);
    a.gas = damp(a.gas, clamp(input.gas, 0, 1), 11, DT);
    a.brake = damp(a.brake, clamp(input.brake, 0, 1), 19, DT);
    a.hand = damp(a.hand, clamp(input.hand, 0, 1), input.hand ? 8 : 4, DT);
    const depth = WET * 0.012;
    a.water = depth * smooth(7, 28, a.v);
    const water = a.water;
    const engine = a.gas * (8.5 - 0.055 * a.v);
    const drag = 0.0017 * a.v * a.v + 0.28 + (1 - a.gas) * 0.85;
    const rolling = 0.014 * Math.abs(a.lat) + 0.008 * Math.abs(a.slip * a.v * a.v) + water * 1.2 + a.hand * (1.6 + 0.35 * a.v);
    const long = engine - 11.8 * a.brake - 6.2 * a.hand - drag - 9.81 * t.g - rolling;
    a.v = clamp(a.v + long * DT, 0, 62);
    a.top = Math.max(a.top, a.v);
    const grip = 14.1 + 0.0018 * a.v * a.v - 0.9 * a.hand - 2 * a.brake - 0.95 * water - WET * 1.7;
    const maxRate = Math.min(a.v * 0.108, Math.max(0.2, grip) / Math.max(1, a.v));
    const headingError = wrap(a.dir - t.h);
    const blend = Math.abs(a.steer);
    const center = (-headingError * (1.45 - 0.9 * blend) - 0.0065 * a.u) * smooth(0.5, 7, a.v);
    const near = road(a.s + clamp(1.4 + a.v * 0.14, 2, 8.5));
    const steer = a.steer * (0.66 + 0.34 * blend) * 1.05;
    const desired = clamp(steer * maxRate * 1.08 + 0.26 * near.k * a.v + center, -maxRate, maxRate);
    a.rate = damp(a.rate, desired, 10.2 - 4 * a.hand, DT);
    const angVel = a.rate * smooth(0.1, 3.5, a.v);
    a.dir = wrap(a.dir + angVel * DT);
    const load = clamp(Math.abs(angVel * a.v) / Math.max(1, grip), 0, 1.5);
    const slipTarget = angVel * (0.07 + 0.1 * load + 0.5 * a.hand) * smooth(3.2, 12, a.v);
    a.slip = damp(a.slip, clamp(slipTarget, -0.48, 0.48), 7.8 - 4.5 * a.hand, DT);
    a.yaw = wrap(a.dir + a.slip);
    a.lat = damp(a.lat, angVel * a.v, 11.5, DT);
    a.slide = clamp(load * 0.36 + a.hand * 0.82, 0, 1) * smooth(3, 14, a.v);
    const e = wrap(a.dir - t.h);
    const ds = Math.max(0, (Math.cos(e) * a.v * DT) / (1 - t.k * a.u));
    a.u += Math.sin(e) * a.v * DT;
    a.s += ds;
    a.hit = Math.max(0, a.hit - DT * 2.5);
    const side = Math.sign(a.u) || 1;
    const margin = t.halfWidth - 1.15;
    if (Math.abs(a.u) > margin) {
      const shock = Math.max(0, Math.sin(e) * side * a.v);
      a.u = side * (margin - 0.01);
      if (shock > 1.05) {
        a.hit = clamp(0.1 + shock * 0.08, 0, 1);
        a.v *= clamp(0.78 - shock * 0.03, 0.35, 0.88);
        a.dir = t.h - side * clamp(0.02 + shock * 0.01, 0.04, 0.16);
        a.rate = -side * 0.1;
        a.slip = clamp(wrap(a.yaw - a.dir) * 0.7, -0.48, 0.48);
        a.yaw = a.dir + a.slip;
      } else {
        a.v = Math.max(0, a.v - DT * (28 + a.v * 0.65));
        if (side * e > 0) a.dir = t.h - side * 0.012;
        a.yaw = a.dir + a.slip;
      }
    }
    a.tick++;
    a.time = a.tick * DT;
    if (a.s >= END) { a.s = END; a.finished = true; }
  }
  function nextTurn(s) {
    for (const [d, len, deg] of TURNS) {
      if (s > d + len * 0.76) continue;
      const radius = Math.abs(len / ((deg * Math.PI) / 180)) || 40;
      const mu = 1.05 * (1 - 0.28 * WET);
      const v = Math.sqrt(Math.max(4, mu * 9.81 * Math.max(8, radius)));
      const speed = Math.round((v * 3.6) / 5) * 5;
      return { distance: d - s, speed, hairpin: Math.abs(deg) > 110, side: Math.sign(deg) };
    }
    return { distance: END - s, speed: 0, finish: true };
  }
  const keys = { gas: 0, brake: 0, steer: 0, hand: 0 };
  const held = new Set();
  function syncSteer() {
    keys.steer = (held.has('right') ? 1 : 0) - (held.has('left') ? 1 : 0);
  }
  window.addEventListener('keydown', e => {
    if (e.code === 'KeyW' || e.code === 'ArrowUp') keys.gas = 1;
    if (e.code === 'KeyS' || e.code === 'ArrowDown') keys.brake = 1;
    if (e.code === 'KeyA' || e.code === 'ArrowLeft') { held.add('left'); syncSteer(); }
    if (e.code === 'KeyD' || e.code === 'ArrowRight') { held.add('right'); syncSteer(); }
    if (e.code === 'Space') keys.hand = 1;
    if (e.code === 'KeyW' || e.code === 'ArrowUp') startRun();
  });
  window.addEventListener('keyup', e => {
    if (e.code === 'KeyW' || e.code === 'ArrowUp') keys.gas = 0;
    if (e.code === 'KeyS' || e.code === 'ArrowDown') keys.brake = 0;
    if (e.code === 'KeyA' || e.code === 'ArrowLeft') { held.delete('left'); syncSteer(); }
    if (e.code === 'KeyD' || e.code === 'ArrowRight') { held.delete('right'); syncSteer(); }
    if (e.code === 'Space') keys.hand = 0;
  });
  document.querySelectorAll('button.pad').forEach(btn => {
    const k = btn.dataset.k;
    const down = e => {
      e.preventDefault();
      btn.classList.add('on');
      btn.setPointerCapture?.(e.pointerId);
      if (k === 'left' || k === 'right') { held.add(k); syncSteer(); }
      else keys[k] = 1;
      startRun();
    };
    const up = e => {
      btn.classList.remove('on');
      if (k === 'left' || k === 'right') { held.delete(k); syncSteer(); }
      else keys[k] = 0;
    };
    btn.addEventListener('pointerdown', down);
    btn.addEventListener('pointerup', up);
    btn.addEventListener('pointercancel', up);
    btn.addEventListener('lostpointercapture', up);
  });
  let car = state();
  let running = false;
  let acc = 0;
  let last = performance.now();
  function startRun() {
    if (running) return;
    running = true;
    document.getElementById('banner').hidden = true;
    document.getElementById('start').hidden = true;
    document.getElementById('hud').hidden = false;
    car = state();
    keys.gas = keys.gas || 1;
  }
  document.getElementById('start').onclick = startRun;
  const samples = [];
  {
    let x = 0, z = 0;
    for (let s = 0; s <= END; s += 4) {
      const t = road(s);
      samples.push({ s, x, z, elev: t.elev, h: t.h });
      x += Math.cos(t.h) * 4;
      z += Math.sin(t.h) * 4;
    }
  }
  function resize() {
    const dpr = Math.min(devicePixelRatio || 1, 2);
    canvas.width = Math.floor(innerWidth * dpr);
    canvas.height = Math.floor(innerHeight * dpr);
    canvas.style.width = innerWidth + 'px';
    canvas.style.height = innerHeight + 'px';
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }
  addEventListener('resize', resize);
  resize();
  function draw() {
    const w = innerWidth, h = innerHeight;
    ctx.fillStyle = '#0b1220';
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = 'rgba(180,200,255,0.08)';
    ctx.lineWidth = 1;
    for (let i = 0; i < 40; i++) {
      const x = (i * 97 + car.time * 120) % w;
      const y = (i * 53 + car.time * 400) % h;
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(x + 2, y + 14);
      ctx.stroke();
    }
    const idx = clamp(Math.floor(car.s / 4), 0, samples.length - 2);
    const a = samples[idx], b = samples[idx + 1];
    const f = (car.s - a.s) / 4;
    const cx = a.x + (b.x - a.x) * f;
    const cz = a.z + (b.z - a.z) * f;
    const ch = a.h + wrap(b.h - a.h) * f;
    const camDist = 28;
    const camX = cx - Math.cos(ch) * camDist;
    const camZ = cz - Math.sin(ch) * camDist;
    const scale = 14;
    function project(x, z, elev) {
      const dx = x - camX, dz = z - camZ;
      const localX = dx * Math.cos(-ch) - dz * Math.sin(-ch);
      const localZ = dx * Math.sin(-ch) + dz * Math.cos(-ch);
      const depth = localZ + 8;
      if (depth < 1) return null;
      const px = w * 0.5 + (localX * scale * 40) / depth;
      const py = h * 0.62 - ((elev + 20) * scale * 0.35) / depth - (localZ * 0.15);
      return { x: px, y: py, d: depth };
    }
    ctx.beginPath();
    let started = false;
    for (let i = Math.max(0, idx - 5); i < Math.min(samples.length, idx + 90); i++) {
      const s = samples[i];
      const side = 5.2;
      const lx = s.x + Math.cos(s.h + Math.PI / 2) * side;
      const lz = s.z + Math.sin(s.h + Math.PI / 2) * side;
      const p = project(lx, lz, s.elev);
      if (!p) continue;
      if (!started) { ctx.moveTo(p.x, p.y); started = true; }
      else ctx.lineTo(p.x, p.y);
    }
    for (let i = Math.min(samples.length, idx + 90) - 1; i >= Math.max(0, idx - 5); i--) {
      const s = samples[i];
      const side = -5.2;
      const lx = s.x + Math.cos(s.h + Math.PI / 2) * side;
      const lz = s.z + Math.sin(s.h + Math.PI / 2) * side;
      const p = project(lx, lz, s.elev);
      if (p) ctx.lineTo(p.x, p.y);
    }
    ctx.closePath();
    const wetGrad = ctx.createLinearGradient(0, h * 0.3, 0, h);
    wetGrad.addColorStop(0, '#1a2438');
    wetGrad.addColorStop(1, '#0e1624');
    ctx.fillStyle = wetGrad;
    ctx.fill();
    ctx.strokeStyle = 'rgba(56,235,255,0.25)';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.beginPath();
    started = false;
    for (let i = Math.max(0, idx - 2); i < Math.min(samples.length, idx + 80); i++) {
      const s = samples[i];
      const p = project(s.x, s.z, s.elev);
      if (!p) continue;
      if (!started) { ctx.moveTo(p.x, p.y); started = true; }
      else ctx.lineTo(p.x, p.y);
    }
    ctx.setLineDash([8, 12]);
    ctx.strokeStyle = 'rgba(255,220,100,0.45)';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.setLineDash([]);
    const carP = project(cx + Math.cos(ch + Math.PI / 2) * car.u, cz + Math.sin(ch + Math.PI / 2) * car.u, road(car.s).elev);
    if (carP) {
      ctx.save();
      ctx.translate(carP.x, carP.y);
      ctx.rotate(car.yaw - ch + car.slip * 0.5);
      ctx.fillStyle = '#ff7837';
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(0, -14);
      ctx.lineTo(9, 12);
      ctx.lineTo(0, 7);
      ctx.lineTo(-9, 12);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      if (car.slide > 0.15) {
        ctx.strokeStyle = 'rgba(200,220,255,' + (0.25 + car.slide * 0.4) + ')';
        ctx.beginPath();
        ctx.moveTo(-6, 10);
        ctx.lineTo(-6 - car.slip * 20, 28);
        ctx.moveTo(6, 10);
        ctx.lineTo(6 - car.slip * 20, 28);
        ctx.stroke();
      }
      ctx.restore();
    }
    ctx.fillStyle = 'rgba(11,18,32,0.15)';
    ctx.fillRect(0, 0, w, h * 0.35);
  }
  function frame(now) {
    requestAnimationFrame(frame);
    const elapsed = Math.min(0.05, (now - last) / 1000);
    last = now;
    if (running && !car.finished) {
      acc += elapsed;
      while (acc >= DT) {
        step(car, keys);
        acc -= DT;
      }
    }
    draw();
    if (running) {
      document.getElementById('spd').textContent = Math.round(car.v * 3.6);
      document.getElementById('time').textContent = car.time.toFixed(2);
      const nt = nextTurn(car.s);
      const el = document.getElementById('apex');
      const sug = document.getElementById('suggest');
      const lbl = document.getElementById('apexLbl');
      if (nt.finish) {
        sug.textContent = 'CHEGADA';
        lbl.textContent = Math.round(nt.distance) + ' m';
        el.className = 'arrow';
      } else {
        sug.textContent = nt.speed + ' km/h';
        lbl.textContent = (nt.hairpin ? 'hairpin · ' : 'curva · ') + Math.max(0, Math.round(nt.distance)) + ' m';
        const over = car.v * 3.6 - nt.speed;
        el.className = 'arrow' + (over > 25 ? ' danger' : over > 10 ? ' hot' : '');
      }
      const info = document.getElementById('info');
      if (car.finished) info.textContent = 'Chegada · pico ' + Math.round(car.top * 3.6) + ' km/h';
      else if (car.slide > 0.4) info.textContent = 'Derrapando · solte um pouco';
      else if (car.hit > 0.05) info.textContent = 'Impacto no rail';
      else if (WET > 0.5) info.textContent = 'Pista molhada · grip reduzido';
      else info.textContent = 'Segure o acelerador · vire nas curvas';
    }
  }
  requestAnimationFrame(frame);
})();
