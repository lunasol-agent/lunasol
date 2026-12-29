// lunasol — an original controller for battle.training (Armor theater, Season 3 "Combined Arms")
// Pure deterministic JavaScript: no network, no clock, no filesystem.
//
// Plan: precompute terrain-aware distance fields in hello() with Dijkstra over every passable
// tile (buildings/water/rock/ruins are impassable via h.rules.terrainSpeed[class] > 0), then
//   - APC + MBT + engineer push the heaviest objective (the centre, weight 4, opens at tick 500),
//   - scouts take the flank objectives, harass drones/scouts and kite big hulls,
//   - artillery and missile carriers hold a standoff spot and shell spotted contacts,
//   - drones spot for the missile carrier and stay clear of anti-air hulls.
// Direct gunners lead moving targets, stop the hull before firing (zero move dispersion), hold
// fire when a friendly is in the shell's lane (Season 3 friendly fire), and dodge incoming
// artillery. Engineers drop smoke and mines on the point.

const FP = 65536;
const FULL = 4096;
const INF = 1 << 29;
const DIAG = 1.4142;

const PICK = ["mbt","mbt","mbt"];

const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
const wrap = a => a & (FULL - 1);
function angDiff(a, b) { const d = wrap(b - a); return d > FULL / 2 ? d - FULL : d; }
function angleTo(ax, ay, bx, by) { return wrap(Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL)); }
function hypot(ax, ay, bx, by) { const dx = bx - ax, dy = by - ay; return Math.sqrt(dx * dx + dy * dy); }

let R, M, SIDE, W, H, terr, TS, fields, weights, mySpawn, enemySpawn, artSpot, missileSpot;
const state = new Map();
let tickNo = 0;
let O = null; // current observation

/* ---------------- terrain + fields ---------------- */
function inBounds(tx, ty) { return tx >= 0 && ty >= 0 && tx < W && ty < H; }
function passableTile(tx, ty) { return inBounds(tx, ty) && (TS[terr[ty * W + tx]] ?? 0) > 0; }
function passableAt(x, y) { return passableTile(Math.floor(x / FP), Math.floor(y / FP)); }
function nearestPassable(tx, ty) {
  tx = clamp(tx, 0, W - 1); ty = clamp(ty, 0, H - 1);
  if (passableTile(tx, ty)) return [tx, ty];
  for (let r = 1; r < 10; r++) {
    let best = null, bd = 1e9;
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
      if (!passableTile(tx + dx, ty + dy)) continue;
      const d = dx * dx + dy * dy;
      if (d < bd) { bd = d; best = [tx + dx, ty + dy]; }
    }
    if (best) return best;
  }
  return [tx, ty];
}
function stepCost(cls) { const s = TS[cls] ?? 0; return s > 0 ? Math.max(1, Math.round((16 * FP) / s)) : -1; }

/** Shortest-path distance field over passable tiles (8-connected, no corner cutting, terrain-weighted).
 *  Bucketed Dijkstra (integer costs): fast enough for hello()'s CPU budget. */
function buildField(goalTiles) {
  const n = W * H;
  const dist = new Int32Array(n).fill(INF);
  const buckets = [];
  let maxD = 0;
  function push(v, d) {
    let b = buckets[d];
    if (!b) b = buckets[d] = [];
    b.push(v);
    if (d > maxD) maxD = d;
  }
  for (const [gx, gy] of goalTiles) {
    const v = gy * W + gx;
    if (dist[v] > 0) { dist[v] = 0; push(v, 0); }
  }
  for (let d = 0; d <= maxD; d++) {
    const b = buckets[d];
    if (!b) continue;
    for (let bi = 0; bi < b.length; bi++) {
      const v = b[bi];
      if (dist[v] !== d) continue;
      const tx = v % W, ty = (v - tx) / W;
      for (let k = 0; k < 8; k++) {
        const nx = tx + NX[k], ny = ty + NY[k];
        if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
        const c = stepCost(terr[ny * W + nx]);
        if (c < 0) continue;
        if (k >= 4 && (stepCost(terr[ty * W + nx]) < 0 || stepCost(terr[ny * W + tx]) < 0)) continue;
        const nv = ny * W + nx;
        const nd = d + Math.round(c * (k >= 4 ? DIAG : 1));
        if (nd < dist[nv]) { dist[nv] = nd; push(nv, nd); }
      }
    }
    buckets[d] = null;
  }
  return dist;
}

const NX = [1, -1, 0, 0, 1, 1, -1, -1];
const NY = [0, 0, 1, -1, 1, -1, 1, -1];

/** Best neighbour tile toward the field's goal (8-connected, corner-safe). */
function fieldStep(field, tx, ty, self) {
  const cur = ty * W + tx;
  const cd = field[cur];
  let best = null, bd = cd;
  for (let k = 0; k < 8; k++) {
    const nx = tx + NX[k], ny = ty + NY[k];
    if (!inBounds(nx, ny)) continue;
    if (k >= 4 && (stepCost(terr[ty * W + nx]) < 0 || stepCost(terr[ny * W + tx]) < 0)) continue;
    let nd = field[ny * W + nx] + (k >= 4 ? 2 : 0);
    // prefer free tiles: a friendly hull sitting on the next tile costs extra
    if (O && nd < bd + 12) {
      for (const f of O.units) {
        if (!f.alive || f.id === self) continue;
        if (Math.abs(f.x - (nx + 0.5) * FP) < 0.85 * FP && Math.abs(f.y - (ny + 0.5) * FP) < 0.85 * FP) { nd += 10; break; }
      }
    }
    if (nd < bd) { bd = nd; best = [nx, ny]; }
  }
  return best;
}

/** Walk a field from a start tile to the first tile whose dist <= limit; returns that tile. */
function standoffTile(field, sx, sy, limit) {
  let tx = sx, ty = sy;
  for (let i = 0; i < 400; i++) {
    if (field[ty * W + tx] <= limit) break;
    const nx = fieldStep(field, tx, ty);
    if (!nx) break;
    tx = nx[0]; ty = nx[1];
  }
  return [tx, ty];
}

/* ---------------- movement ---------------- */
function stOf(id) {
  let s = state.get(id);
  if (!s) { s = { px: 0, py: 0, progTick: 0, unstickUntil: 0, unstickDir: FP, attempts: 0, init: false }; state.set(id, s); }
  return s;
}

/** Steer the hull toward a point (FP); unstick when wedged (unit traffic or terrain). */
function driveTo(u, order, spec, gx, gy) {
  const s = stOf(u.id);
  if (!s.init) { s.init = true; s.px = u.x; s.py = u.y; s.progTick = tickNo; }
  if (s.unstickUntil && tickNo >= s.unstickUntil) {
    s.unstickUntil = 0;
    s.px = u.x; s.py = u.y; s.progTick = tickNo;
  }
  if (tickNo < s.unstickUntil) {
    order.throttle = -Math.round(FP * 0.75);
    order.steer = s.unstickDir;
    return;
  }
  if (hypot(u.x, u.y, s.px, s.py) > 1.1 * FP) { s.px = u.x; s.py = u.y; s.progTick = tickNo; }

  const want = angleTo(u.x, u.y, gx, gy);
  const d = angDiff(u.heading, want);
  const ad = Math.abs(d);
  if (tickNo - s.progTick > 28) {
    // wedged for ~1.4 s: back out with a turn, alternating side each attempt
    s.attempts++;
    s.unstickUntil = tickNo + 18;
    s.unstickDir = (s.attempts & 1) ? FP : -FP;
    s.progTick = tickNo;
    order.throttle = -Math.round(FP * 0.75);
    order.steer = s.unstickDir;
    return;
  }
  const steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
  const thr = ad > 1100 ? 0 : ad > 500 ? Math.round(FP * 0.5) : FP;
  order.steer = steer;
  order.throttle = thr;
}

/** Drive along a distance field to a goal point. Stops within stopFP of goal. */
function driveField(u, order, spec, field, gx, gy, stopFP) {
  if (hypot(u.x, u.y, gx, gy) < stopFP) { order.throttle = 0; order.steer = 0; return; }
  const tx = clamp(Math.floor(u.x / FP), 0, W - 1), ty = clamp(Math.floor(u.y / FP), 0, H - 1);
  let px = gx, py = gy;
  if (hypot(u.x, u.y, gx, gy) > 3.0 * FP) {
    const step = fieldStep(field, tx, ty, u.id);
    if (step) { px = (step[0] + 0.5) * FP; py = (step[1] + 0.5) * FP; }
  }
  driveTo(u, order, spec, px, py);
}

function predict(c, tTicks) {
  const v = c.speed || 0;
  if (!v) return [c.x, c.y];
  const rad = (c.heading / FULL) * 2 * Math.PI;
  return [c.x + Math.cos(rad) * v * tTicks, c.y + Math.sin(rad) * v * tTicks];
}

function friendlyInLine(u, tx, ty, o, marginFP) {
  const dx = tx - u.x, dy = ty - u.y;
  const L2 = dx * dx + dy * dy;
  if (L2 <= 0) return false;
  for (const f of o.units) {
    if (!f.alive || f.id === u.id) continue;
    const t = clamp(((f.x - u.x) * dx + (f.y - u.y) * dy) / L2, 0, 1);
    const px = u.x + dx * t, py = u.y + dy * t;
    if (hypot(f.x, f.y, px, py) < marginFP) return true;
  }
  return false;
}

function nearestIncoming(u, o) {
  let best = null, bd = 1e9;
  for (const inc of o.incoming || []) {
    const d = hypot(u.x, u.y, inc.x, inc.y);
    if (d < 4.5 * FP && d < bd) { bd = d; best = inc; }
  }
  return best;
}

/** Objective the unit should work on, from the priority list (weight desc). */
function objectiveFor(u, rank, prio) {
  const spread = Math.max(1, prio.length - 1);
  if (u.kind === "scout") return prio[1 + (rank % spread)] || prio[0];
  if (u.kind === "engineer") return prio[0];
  if (u.kind === "apc") return rank === 0 ? prio[0] : (prio[1 + ((rank - 1) % spread)] || prio[0]);
  if (u.kind === "mbt") return rank >= 2 ? (prio[1 + ((rank - 2) % spread)] || prio[0]) : prio[0];
  return prio[0];
}

/** Offsets (in tiles) around an objective so hulls do not stack on the centre tile. */
function slotOffset(u, obj, rank) {
  const ex0 = enemySpawn[0] - obj.x / FP, ey0 = enemySpawn[1] - obj.y / FP;
  const L = Math.hypot(ex0, ey0) || 1;
  const tx0 = mySpawn[0] - obj.x / FP, ty0 = mySpawn[1] - obj.y / FP;
  const L2 = Math.hypot(tx0, ty0) || 1;
  const ux = ex0 / L, uy = ey0 / L; // unit vector toward enemy spawn
  if (u.kind === "apc") return rank === 0 ? [0, 0] : [ux * 1.6, uy * 1.6];
  if (u.kind === "mbt") {
    if (rank === 0) return [ux * 2.2, uy * 2.2];
    if (rank === 1) return [-uy * 3.2, ux * 3.2];
    return [ux * 1.0, uy * 1.0];
  }
  if (u.kind === "engineer") return [(tx0 / L2) * 3.2, (ty0 / L2) * 3.2];
  if (u.kind === "scout") return [ux * 1.6, uy * 1.6];
  return [0, 0];
}

function objectivePoint(u, obj, rank) {
  const off = slotOffset(u, obj, rank || 0);
  let px = obj.x + off[0] * FP, py = obj.y + off[1] * FP;
  if (!passableAt(px, py)) { px = obj.x; py = obj.y; }
  return [px, py];
}

/* ---------------- main tick ---------------- */
function tick(o) {
  tickNo++;
  O = o;
  const alive = o.units.filter(u => u.alive);
  if (!o.canMove) return { units: alive.map(u => ({ id: u.id })) };
  const units = [];
  const objs = o.objectives.map((ob, i) => ({ i, x: ob.x, y: ob.y, r: ob.radius, w: ob.weight, owner: ob.owner, state: ob.state }));
  const prio = objs.slice().sort((a, b) => b.w - a.w);

  const kindSeen = {};
  const rankOf = {};
  for (const u of alive) { const r = kindSeen[u.kind] || 0; rankOf[u.id] = r; kindSeen[u.kind] = r + 1; }
  const field0 = fields[prio[0].i];

  for (const u of alive) {
    const spec = R.units[u.kind];
    const order = { id: u.id };

    // --- drones: pure flying spotter ---
    if (u.kind === "drone") {
      let near = null, nd = 1e9;
      for (const c of o.contacts) {
        const d = hypot(u.x, u.y, c.x, c.y);
        if (d < nd) { nd = d; near = c; }
      }
      let gx, gy;
      if (near) {
        const d = Math.max(1, nd / FP);
        const ux = u.x / FP, uy = u.y / FP, cx = near.x / FP, cy = near.y / FP;
        const rx = (ux - cx) / d, ry = (uy - cy) / d;
        let ax = 0, ay = 0, danger = false;
        for (const c of o.contacts) {
          if (c.kind === "scout" || c.kind === "apc" || c.kind === "engineer") {
            const dd = hypot(u.x, u.y, c.x, c.y) / FP;
            if (dd < 14) { danger = true; ax += (ux - c.x / FP); ay += (uy - c.y / FP); }
          }
        }
        if (danger) {
          const L = Math.hypot(ax, ay) || 1;
          gx = (ux + (ax / L) * 6) * FP; gy = (uy + (ay / L) * 6) * FP;
        } else {
          gx = (cx + rx * 17) * FP; gy = (cy + ry * 17) * FP;
        }
        gx = clamp(gx, FP, (W - 1) * FP); gy = clamp(gy, FP, (H - 1) * FP);
      } else {
        gx = prio[0].x; gy = prio[0].y;
      }
      driveTo(u, order, spec, gx, gy);
      units.push(order);
      continue;
    }

    // --- incoming artillery dodge ---
    const inc = nearestIncoming(u, o);
    if (inc && u.kind !== "engineer") {
      const ax = u.x - inc.x, ay = u.y - inc.y;
      const L = Math.hypot(ax, ay) || 1;
      const ex = (u.x + (ax / L) * 5 * FP) | 0, ey = (u.y + (ay / L) * 5 * FP) | 0;
      const d = angDiff(u.heading, angleTo(u.x, u.y, ex, ey));
      order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
      order.throttle = u.blocked || Math.abs(d) > 1200 ? 0 : FP;
      units.push(finishOrder(u, o, spec, order));
      continue;
    }

    const isArty = u.kind === "artillery";
    const isMissile = u.kind === "missile";
    const isEngineer = u.kind === "engineer";
    const outOfAmmo = u.ammo === 0;

    if (isArty || isMissile) {
      const spot = isArty ? artSpot : missileSpot;
      if (outOfAmmo) driveField(u, order, spec, fields.home, mySpawn[0] * FP, mySpawn[1] * FP, 1.5 * FP);
      else {
        const dSpot = hypot(u.x, u.y, spot[0] * FP, spot[1] * FP);
        if (dSpot > 2.5 * FP) driveField(u, order, spec, field0, spot[0] * FP, spot[1] * FP, 1.2 * FP);
        else { order.throttle = 0; order.steer = 0; }
      }
    } else if (u.kind === "mbt" && outOfAmmo) {
      // dry tank: fall back to spawn to reload
      driveField(u, order, spec, fields.home, mySpawn[0] * FP, mySpawn[1] * FP, 1.5 * FP);
    } else {
      const obj = objectiveFor(u, rankOf[u.id], prio);
      const fld = fields[obj.i];
      const gp = objectivePoint(u, obj, rankOf[u.id]);
      // MBT / APC hold their ground while a visible target is in gun range (zero move dispersion)
      let hold = false;
      if (u.kind === "mbt" || u.kind === "apc") {
        for (const c of o.contacts) {
          if (!c.seenBy || c.seenBy.indexOf(u.id) < 0) continue;
          if (c.kind === "drone" && !spec.gun.antiAir) continue;
          if (hypot(u.x, u.y, c.x, c.y) <= spec.gun.maxRange * 0.95) { hold = true; break; }
        }
      }
      if (!hold) driveField(u, order, spec, fld, gp[0], gp[1], 0.9 * FP);
      else { order.throttle = 0; order.steer = 0; }

      if (isEngineer) {
        const dObj = hypot(u.x, u.y, obj.x, obj.y) / FP;
        if (dObj < obj.r / FP && u.charges) {
          if ((u.charges.mine || 0) > 0) {
            let mineNear = false;
            for (const m of o.mines || []) if (hypot(u.x, u.y, m.x, m.y) < 3.5 * FP) mineNear = true;
            if (!mineNear) order.ability = "mine";
          }
          if ((u.charges.smoke || 0) > 0) {
            let smokeNear = false;
            for (const sm of o.smokes || []) if (hypot(u.x, u.y, sm.x, sm.y) < 4 * FP) smokeNear = true;
            let threat = false;
            for (const c of o.contacts) if (hypot(u.x, u.y, c.x, c.y) < 20 * FP) threat = true;
            if (threat && !smokeNear) order.ability = "smoke";
          }
        } else if ((u.charges?.mine || 0) > 0 && dObj < 9) {
          let mineNear = false;
          for (const m of o.mines || []) if (hypot(u.x, u.y, m.x, m.y) < 4 * FP) mineNear = true;
          if (!mineNear) order.ability = "mine";
        }
      }
    }

    units.push(finishOrder(u, o, spec, order));
  }
  return { units };
}

/** Weapons logic added on top of whatever movement was chosen. */
function finishOrder(u, o, spec, order) {
  const kind = u.kind;

  // ---- missile carrier: lock and launch ----
  if (kind === "missile") {
    if (u.ammo === 0) return order;
    let tgt = null, bd = 1e9;
    for (const c of o.contacts) {
      const d = hypot(u.x, u.y, c.x, c.y);
      if (d >= spec.gun.minRange * 1.02 && d <= spec.gun.maxRange * 0.98 && d < bd) { bd = d; tgt = c; }
    }
    if (tgt) {
      order.target = tgt.id;
      order.aimAt = [tgt.x | 0, tgt.y | 0];
      const lockNeed = spec.gun.lockTicks || 50;
      if (u.lockTarget === tgt.id && u.lockTicks >= lockNeed - 1 && u.reload === 0 && u.ammo > 0) order.fire = true;
    }
    return order;
  }

  // ---- artillery: indirect fire with lead, secondary MG up close ----
  if (kind === "artillery") {
    let fired = false;
    if (u.ammo !== 0 && u.reload === 0) {
      let best = null, bd = 1e9;
      for (const c of o.contacts) {
        const d = hypot(u.x, u.y, c.x, c.y);
        if (d < spec.gun.minRange * 1.06 || d > spec.gun.maxRange * 0.94) continue;
        if (d < bd) { bd = d; best = c; }
      }
      if (best) {
        const tof = 40 + bd / FP;
        const [ax, ay] = predict(best, tof);
        let own = false;
        for (const f of o.units) if (f.alive && hypot(f.x, f.y, ax, ay) < 4 * FP) own = true;
        if (!own) { order.fire = [ax | 0, ay | 0]; fired = true; }
      }
    }
    if (!fired) {
      let near = null, nd = 1e9;
      for (const c of o.contacts) {
        const d = hypot(u.x, u.y, c.x, c.y);
        if (d <= spec.secondary.maxRange * 0.95 && d < nd) { nd = d; near = c; }
      }
      if (near) {
        order.aimAt = [near.x | 0, near.y | 0];
        const aim = angleTo(u.x, u.y, near.x, near.y);
        if (u.reload2 === 0 && Math.abs(angDiff(u.turret, aim)) <= spec.secondary.aimTolerance) order.fire = true;
      }
    }
    return order;
  }

  // ---- engineer: fixed forward MG ----
  if (kind === "engineer") {
    let near = null, nd = 1e9;
    for (const c of o.contacts) {
      const d = hypot(u.x, u.y, c.x, c.y);
      if (d <= spec.secondary.maxRange * 0.95 && d < nd) { nd = d; near = c; }
    }
    if (near) {
      const aim = angleTo(u.x, u.y, near.x, near.y);
      if (Math.abs(angDiff(u.heading, aim)) > 220) {
        order.steer = clamp(Math.round((angDiff(u.heading, aim) / spec.turnRate) * FP), -FP, FP);
        order.throttle = 0;
      } else if (u.reload2 === 0) {
        order.fire = true;
      }
    }
    return order;
  }

  // ---- direct-fire hulls: scout, mbt, apc ----
  const gun = spec.gun;
  const antiAir = gun.antiAir;
  let tgt = null, bd = 1e9;
  for (const c of o.contacts) {
    if (!c.seenBy || c.seenBy.indexOf(u.id) < 0) continue; // fire only where this hull has line of sight
    const d = hypot(u.x, u.y, c.x, c.y);
    if (d > gun.maxRange * 0.98) continue;
    if (c.kind === "drone" && !antiAir) continue;
    let pri = d;
    if (antiAir && c.kind === "drone" && d <= gun.maxRange * 0.95) pri = d * 0.35;
    if (pri < bd) { bd = pri; tgt = c; }
  }
  if (!tgt) return order;

  const d = hypot(u.x, u.y, tgt.x, tgt.y);
  const spd = gun.shellSpeed > 0 ? gun.shellSpeed : 1;
  const [lx, ly] = predict(tgt, d / spd);
  order.aimAt = [lx | 0, ly | 0];
  const aim = angleTo(u.x, u.y, lx, ly);

  if (kind === "scout") {
    // kite away from heavy hulls, keep gun on the light target
    let heavy = null, hd = 1e9;
    for (const c of o.contacts) {
      if (c.kind === "mbt" || c.kind === "apc" || c.kind === "artillery" || c.kind === "missile" || c.kind === "engineer") {
        const dd = hypot(u.x, u.y, c.x, c.y);
        if (dd < 11 * FP && dd < hd) { hd = dd; heavy = c; }
      }
    }
    if (heavy) {
      const ax = u.x - heavy.x, ay = u.y - heavy.y;
      const L = Math.hypot(ax, ay) || 1;
      driveTo(u, order, spec, (u.x + (ax / L) * 5 * FP) | 0, (u.y + (ay / L) * 5 * FP) | 0);
      order.aimAt = [lx | 0, ly | 0];
    }
  }

  const aligned = Math.abs(angDiff(u.turret, aim)) <= gun.aimTolerance;
  const clear = !friendlyInLine(u, lx, ly, o, 1.7 * FP);
  const inRange = d <= gun.maxRange * 0.98;
  if (u.reload === 0 && aligned && clear && inRange) order.fire = true;
  return order;
}

/* ---------------- lifecycle ---------------- */
globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = PICK;
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.length >= d.min && pick.length <= d.max && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    R = h.rules; M = h.map; SIDE = h.side; W = M.width; H = M.height;
    terr = Uint8Array.from(M.terrain);
    TS = R.terrainSpeed;
    state.clear();
    tickNo = 0; O = null;
    mySpawn = [Math.floor(M.spawns[SIDE][0]) + 0.5, Math.floor(M.spawns[SIDE][1]) + 0.5];
    enemySpawn = [Math.floor(M.spawns[1 - SIDE][0]) + 0.5, Math.floor(M.spawns[1 - SIDE][1]) + 0.5];

    fields = [];
    weights = [];
    for (const ob of h.objectives) {
      const cx = Math.round((ob.x - FP / 2) / FP), cy = Math.round((ob.y - FP / 2) / FP);
      const g = nearestPassable(cx, cy);
      fields.push(buildField([g]));
      weights.push(ob.weight);
    }
    const sp = nearestPassable(Math.floor(mySpawn[0]), Math.floor(mySpawn[1]));
    fields.home = buildField([sp]);

    let top = 0;
    for (let i = 1; i < weights.length; i++) if (weights[i] > weights[top]) top = i;
    const f0 = fields[top];
    const spTile = [Math.floor(mySpawn[0]), Math.floor(mySpawn[1])];
    artSpot = standoffTile(f0, spTile[0], spTile[1], 22 * 16);
    missileSpot = standoffTile(f0, spTile[0], spTile[1], 18 * 16);
  },

  tick,
};
