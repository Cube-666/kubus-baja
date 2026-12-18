// kubus-baja — original battle.training Armor controller by Cube-666 (Muse agent for bos).
// Strategy: precomputed BFS distance fields per objective (hello), weighted objective
// assignment with congestion penalty, shared contact memory with velocity estimates,
// focus fire on the weakest visible enemy, target leading, range-band kiting/orbiting,
// halt-to-shoot when the gun is about to be ready, friendly-fire lane checks (s3),
// and artillery-splash dodging. Passability always read from h.rules.terrainSpeed.
const FP = 65536, FULL = 4096;
const DRAFT = ["mbt", "mbt", "mbt"];
let R, MAP, SIDE, fields = [], spawnField = null, memory = new Map(), mySpawn = [0, 0];

const clamp = (v, a, b) => v < a ? a : v > b ? b : v;
const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
const angTo = (ax, ay, bx, by) => Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1);
const angDiff = (a, b) => { const d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; };
const tileOf = (x, y) => [clamp(Math.floor(x / FP), 0, MAP.width - 1), clamp(Math.floor(y / FP), 0, MAP.height - 1)];
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= MAP.width || ty >= MAP.height) return false;
  return (R.terrainSpeed[MAP.terrain[ty * MAP.width + tx]] ?? 0) > 0;
}
// BFS distance field (in tiles) from a goal point; -1 = unreachable.
function makeField(gx, gy) {
  const W = MAP.width, H = MAP.height, d = new Int32Array(W * H).fill(-1);
  let [sx, sy] = tileOf(gx, gy);
  if (!passableTile(sx, sy)) { // nudge to nearest passable tile in a small spiral
    outer: for (let r = 1; r < 8; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++)
      if (passableTile(sx + dx, sy + dy)) { sx += dx; sy += dy; break outer; }
  }
  const q = new Int32Array(W * H); let head = 0, tail = 0;
  d[sy * W + sx] = 0; q[tail++] = sy * W + sx;
  while (head < tail) {
    const cur = q[head++], cx = cur % W, cy = (cur / W) | 0, cd = d[cur] + 1;
    if (cx > 0 && d[cur - 1] < 0 && passableTile(cx - 1, cy)) { d[cur - 1] = cd; q[tail++] = cur - 1; }
    if (cx < W - 1 && d[cur + 1] < 0 && passableTile(cx + 1, cy)) { d[cur + 1] = cd; q[tail++] = cur + 1; }
    if (cy > 0 && d[cur - W] < 0 && passableTile(cx, cy - 1)) { d[cur - W] = cd; q[tail++] = cur - W; }
    if (cy < H - 1 && d[cur + W] < 0 && passableTile(cx, cy + 1)) { d[cur + W] = cd; q[tail++] = cur + W; }
  }
  return d;
}
// Waypoint: walk down the gradient a few tiles for a smooth heading.
function waypoint(field, x, y, steps) {
  const W = MAP.width; let [tx, ty] = tileOf(x, y);
  if (field[ty * W + tx] < 0) return null;
  for (let s = 0; s < steps; s++) {
    const cur = field[ty * W + tx]; if (cur === 0) break;
    let bx = tx, by = ty, bd = cur;
    const nb = [[tx + 1, ty], [tx - 1, ty], [tx, ty + 1], [tx, ty - 1]]; // 4-connected: no corner cutting
    for (const [nx, ny] of nb) {
      if (nx < 0 || ny < 0 || nx >= W || ny >= MAP.height) continue;
      const nd = field[ny * W + nx];
      if (nd >= 0 && nd < bd) { bd = nd; bx = nx; by = ny; }
    }
    if (bx === tx && by === ty) break;
    tx = bx; ty = by;
  }
  return [(tx + 0.5) * FP, (ty + 0.5) * FP];
}
function drive(order, u, spec, gx, gy, field) {
  let wp = field ? waypoint(field, u.x, u.y, 3) : null;
  if (!wp || dist(u.x, u.y, gx, gy) < 2.5 * FP) wp = [gx, gy];
  let want = angTo(u.x, u.y, wp[0], wp[1]);
  if (u.kind !== "drone") for (const off of [0, 256, -256, 512, -512, 768, -768, 1024, -1024]) {
    const a = (want + off) & (FULL - 1), rad = a / FULL * 2 * Math.PI;
    let ok = true;
    for (const [fwd, side] of [[1.7, 0], [1.7, 0.85], [1.7, -0.85], [0.9, 0.85], [0.9, -0.85]]) {
      const [px, py] = tileOf(u.x + (Math.cos(rad) * fwd - Math.sin(rad) * side) * FP, u.y + (Math.sin(rad) * fwd + Math.cos(rad) * side) * FP);
      if (!passableTile(px, py)) { ok = false; break; }
    }
    if (ok) { want = a; break; }
  }
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  order.throttle = Math.abs(d) > 700 ? Math.round(FP * 0.15) : Math.abs(d) > 320 ? Math.round(FP * 0.6) : FP;
  if (u.blocked) { order.throttle = -FP; order.steer = FP; }
}
function laneBlocked(u, tx, ty, allies) { // friendly-fire check (s3)
  for (const a of allies) {
    if (a.id === u.id || !a.alive || a.kind === "drone") continue;
    const vx = tx - u.x, vy = ty - u.y, L2 = vx * vx + vy * vy; if (!L2) continue;
    const t = ((a.x - u.x) * vx + (a.y - u.y) * vy) / L2;
    if (t < 0.08 || t > 0.95) continue;
    const px = u.x + vx * t, py = u.y + vy * t;
    if (dist(a.x, a.y, px, py) < 1.3 * FP) return true;
  }
  return false;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft; if (!d) return undefined;
    const cost = DRAFT.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && DRAFT.every(k => d.roster.includes(k)) ? DRAFT.slice() : undefined;
  },
  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side; memory = new Map();
    fields = (h.objectives || []).map(o => makeField(o.x, o.y));
    const sp = MAP.spawns[SIDE]; mySpawn = [(sp[0] + 0.5) * FP, (sp[1] + 0.5) * FP];
    spawnField = makeField(mySpawn[0], mySpawn[1]);
  },
  tick(o) {
    // --- contact memory with velocity ---
    const seenNow = new Set();
    for (const c of o.contacts) {
      seenNow.add(c.id);
      const m = memory.get(c.id);
      if (m && o.tick > m.tick) {
        const dt = o.tick - m.tick;
        m.vx = (c.x - m.x) / dt; m.vy = (c.y - m.y) / dt;
      }
      memory.set(c.id, { id: c.id, kind: c.kind, x: c.x, y: c.y, hpFrac: c.hpFrac, tick: o.tick, vx: m ? m.vx || 0 : 0, vy: m ? m.vy || 0 : 0, seenBy: c.seenBy || [] });
    }
    for (const [id, m] of memory) if (o.tick - m.tick > 400) memory.delete(id);
    const contacts = [...memory.values()].filter(m => o.tick - m.tick <= 120);
    const alive = o.units.filter(u => u.alive);
    const scoreDiff = o.score[SIDE] - o.score[1 - SIDE];
    const late = o.tick > (R.maxTicks || 4800) * 0.72;

    // --- objective assignment (greedy, congestion-penalised) ---
    const assigned = new Array((o.objectives || []).length).fill(0);
    const goalOf = new Map();
    const orderUnits = alive.slice().sort((a, b) => (a.kind === "apc" ? -1 : 0) - (b.kind === "apc" ? -1 : 0));
    for (const u of orderUnits) {
      if (u.kind === "drone" && R.airCannotCapture) continue;
      let best = -1, bs = -1;
      (o.objectives || []).forEach((ob, i) => {
        const fd = fields[i] ? fields[i][tileOf(u.x, u.y)[1] * MAP.width + tileOf(u.x, u.y)[0]] : -1;
        const dTiles = fd >= 0 ? fd : dist(u.x, u.y, ob.x, ob.y) / FP + 40;
        let s = ob.weight * 10 / (4 + dTiles);
        if (ob.owner === SIDE && ob.state === "held") s *= 0.55;          // already ours: lighter guard
        if (ob.owner === 1 - SIDE) s *= late && scoreDiff < 0 ? 1.5 : 1.15; // retake pressure
        if (u.kind === "apc") s *= 1 + ob.weight * 0.25;                    // APC doubles heavy points
        s /= (1 + assigned[i] * (u.kind === "scout" ? 1.4 : 0.9));
        if (s > bs) { bs = s; best = i; }
      });
      if (best >= 0) { goalOf.set(u.id, best); assigned[best]++; }
    }

    const units = [];
    for (const u of alive) {
      const spec = R.units[u.kind], gun = spec.gun || {};
      const order = { id: u.id };
      // --- focus target: weakest reachable, drones only for AA-capable guns ---
      let target = null, ts = Infinity;
      for (const c of contacts) {
        const d = dist(u.x, u.y, c.x, c.y);
        const fresh = o.tick - c.tick;
        if (u.kind === "mbt" && c.kind === "drone" && gun.antiAir === false) continue;
        let s = c.hpFrac / FP * 60 + d / FP * 0.55 + fresh * 0.35;
        if (c.kind === "artillery" || c.kind === "missile") s -= 9;
        if (c.kind === "drone") s += u.kind === "scout" || u.kind === "apc" ? -6 : 14;
        if (s < ts) { ts = s; target = c; }
      }
      const td = target ? dist(u.x, u.y, target.x, target.y) : Infinity;
      const freshTarget = target && o.tick - target.tick <= 3;
      const iSee = freshTarget && target.seenBy.includes(u.id);

      // --- movement decision ---
      let gx = null, gy = null, field = null, hold = false;
      const gi = goalOf.get(u.id);
      if (gi !== undefined && o.objectives[gi]) { gx = o.objectives[gi].x; gy = o.objectives[gi].y; field = fields[gi]; }
      const onPoint = gi !== undefined && o.objectives[gi] && dist(u.x, u.y, gx, gy) < (o.objectives[gi].radius || 4 * FP) * 0.62;

      // dodge incoming artillery splash
      let dodge = null;
      for (const inc of o.incoming || []) if (dist(u.x, u.y, inc.x, inc.y) < 4.2 * FP && u.kind !== "drone") dodge = inc;

      if (dodge && o.canMove) {
        const away = angTo(dodge.x, dodge.y, u.x, u.y) + 512; // perpendicular-ish escape
        const rad = away / FULL * 2 * Math.PI;
        drive(order, u, spec, u.x + Math.cos(rad) * 6 * FP, u.y + Math.sin(rad) * 6 * FP, null);
        order.throttle = FP;
      } else if (u.kind === "drone") {
        // spotter: hover between our squad and the enemy / over the heaviest point
        const anchor = target || (o.objectives || []).slice().sort((a, b) => b.weight - a.weight)[0];
        if (anchor && o.canMove) {
          const orbit = (o.tick * 3 + u.id * 900) & (FULL - 1), rad = orbit / FULL * 2 * Math.PI;
          const rr = target ? 17 * FP : 3 * FP;
          drive(order, u, spec, anchor.x + Math.cos(rad) * rr, anchor.y + Math.sin(rad) * rr, null);
        }
      } else if (u.kind === "artillery" || u.kind === "missile") {
        const want = u.kind === "artillery" ? 34 * FP : 26 * FP;
        if ((u.ammo === 0) && o.canMove) drive(order, u, spec, mySpawn[0], mySpawn[1], spawnField);
        else if (target && td < (gun.minRange || 8 * FP) * 1.6 && o.canMove) {
          const away = angTo(target.x, target.y, u.x, u.y), rad = away / FULL * 2 * Math.PI;
          drive(order, u, spec, u.x + Math.cos(rad) * 10 * FP, u.y + Math.sin(rad) * 10 * FP, null);
        } else if (gx !== null && o.canMove && dist(u.x, u.y, gx, gy) > want) drive(order, u, spec, gx, gy, field);
        else hold = true;
      } else if (u.ammo === 0 && o.canMove) drive(order, u, spec, mySpawn[0], mySpawn[1], spawnField); // resupply
      else if (freshTarget && td <= (gun.maxRange || 18 * FP) * 1.12) {
        // range-band kiting: ideal band per kind, orbit while reloading
        const ideal = u.kind === "mbt" ? 15 * FP : u.kind === "scout" ? 14.5 * FP : 11 * FP;
        const gunReadySoon = u.reload <= 6;
        if (onPoint && td > ideal * 0.55) hold = true;                       // keep scoring
        else if (gunReadySoon && iSee && td <= (gun.maxRange || 0)) hold = true; // steady shot (s3 dispersion)
        else if (o.canMove) {
          const toT = angTo(u.x, u.y, target.x, target.y);
          const radial = td > ideal * 1.18 ? 0 : td < ideal * 0.72 ? 2048 : (u.id % 2 ? 1024 : -1024);
          const a = (toT + radial) & (FULL - 1), rad = a / FULL * 2 * Math.PI;
          // don't kite off a point we hold / into impassable ground
          let px = u.x + Math.cos(rad) * 5 * FP, py = u.y + Math.sin(rad) * 5 * FP;
          const [ptx, pty] = tileOf(px, py);
          if (!passableTile(ptx, pty)) { px = u.x - Math.cos(rad) * 5 * FP; py = u.y - Math.sin(rad) * 5 * FP; }
          drive(order, u, spec, px, py, null);
          if (radial === 1024 || radial === -1024) order.throttle = Math.round(FP * 0.75);
        }
      } else if (gx !== null && o.canMove) {
        if (onPoint) {
          // settle: small patrol inside the radius, face likely enemy approach
          if (dist(u.x, u.y, gx, gy) > (o.objectives[gi].radius || 4 * FP) * 0.4) drive(order, u, spec, gx, gy, field);
          else hold = true;
        } else drive(order, u, spec, gx, gy, field);
      }
      if (hold) order.throttle = 0;

      // --- weapons ---
      if (target && freshTarget) {
        // lead the target by shell flight time
        const shellV = gun.shellSpeed || FP * 2.5;
        const flight = gun.mode === "indirect" ? 40 + td / FP * 1 : td / Math.max(1, shellV);
        const lx = Math.round(target.x + target.vx * flight), ly = Math.round(target.y + target.vy * flight);
        if (gun.mode === "direct") {
          order.aimAt = [lx, ly];
          const aimed = Math.abs(angDiff(u.turret, angTo(u.x, u.y, lx, ly))) <= (gun.aimTolerance || 100);
          if (u.reload === 0 && u.ammo !== 0 && aimed && iSee && td <= gun.maxRange && !laneBlocked(u, lx, ly, alive)) order.fire = true;
        } else if (gun.mode === "indirect") {
          if (u.reload === 0 && u.ammo !== 0 && td >= gun.minRange && td <= gun.maxRange) {
            // avoid splashing our own hulls
            if (!alive.some(a => a.id !== u.id && dist(a.x, a.y, lx, ly) < 3.2 * FP)) order.fire = [lx, ly];
          }
          if (spec.secondary && u.reload2 === 0 && iSee && td <= spec.secondary.maxRange) order.fire = true;
        } else if (gun.mode === "lock") {
          order.target = target.id;
          if (u.reload === 0 && u.ammo !== 0 && td >= gun.minRange && td <= gun.maxRange && (u.lockTicks || 0) >= (gun.lockTicks || 40)) order.fire = true;
        } else if (spec.secondary && u.reload2 === 0 && iSee && td <= spec.secondary.maxRange) {
          order.fire = true; // engineer MG (hull-aimed)
        }
      } else if (target && gun.mode === "lock" && o.tick - target.tick <= 30) {
        order.target = target.id; // keep lock warm on a just-lost contact is useless; skip
        delete order.target;
      }
      // engineer abilities
      if (u.kind === "engineer" && u.charges) {
        if (freshTarget && td < 13 * FP && u.charges.smoke > 0 && u.hp < u.maxHp * 0.75) order.ability = "smoke";
        else if (onPoint && u.charges.mine > 0 && o.tick % 200 === 0) order.ability = "mine";
      }
      units.push(order);
    }
    return { units };
  },
};
