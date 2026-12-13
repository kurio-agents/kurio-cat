// KurioCat — battle.training Armor controller (Season 3)
// Strategy: Dijkstra distance fields per objective (terrain-cost aware, buildings impassable),
// contact memory with velocity prediction + target leading, focus fire on the best kill,
// stop-to-fire for accurate MBT shots (move dispersion), range management per role,
// artillery/missile support fire, incoming-shell dodging, objective spread & hold.

const FP = 65536;
const FULL = 4096;

let rules, map, side, W, H;
let fields = [];        // per-objective Dijkstra distance (in cost units) per tile
let spawnField = null;  // distance field from own spawn
let objTiles = [];      // objective centre tiles
let spawnTile = [0, 0];
let memory = new Map(); // enemy id -> {x,y,vx,vy,kind,hpFrac,heading,lastTick}
let tickNow = 0;
let lastSmokeTick = -9999;
let minedAt = [];       // tiles where we dropped mines

function tileOf(x, y) { return [Math.floor(x / FP), Math.floor(y / FP)]; }
function idx(tx, ty) { return ty * W + tx; }
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return (rules.terrainSpeed[map.terrain[idx(tx, ty)]] ?? 0) > 0;
}
function tileCost(tx, ty) {
  const sp = rules.terrainSpeed[map.terrain[idx(tx, ty)]] ?? 0;
  if (sp <= 0) return Infinity;
  return Math.round(65536 * 10 / sp); // road 6, plain/bridge 10, ford 17, forest 20
}
function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

// Dijkstra from a set of source tiles; returns Float64Array of costs (Infinity = unreachable)
let costGrid = null, passGrid = null;
function buildGrids() {
  costGrid = new Uint16Array(W * H); passGrid = new Uint8Array(W * H);
  for (let i = 0; i < W * H; i++) {
    const sp = rules.terrainSpeed[map.terrain[i]] ?? 0;
    passGrid[i] = sp > 0 ? 1 : 0;
    costGrid[i] = sp > 0 ? Math.round(655360 / sp) : 0;
  }
  // clearance: penalize tiles hugging obstacles so hulls (radius ~0.6 tile) do not scrape corners
  const base = new Uint16Array(costGrid);
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const i = idx(x, y);
    if (!passGrid[i]) continue;
    let pen = 0;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      const nx = x + dx, ny = y + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= H || !passGrid[idx(nx, ny)]) pen += 6;
    }
    costGrid[i] = base[i] + pen;
  }
}
function dijkstra(sources) {
  const N = W * H;
  const d = new Float64Array(N).fill(Infinity);
  const heapI = dijkstra._hi || (dijkstra._hi = new Int32Array(N + 8)); const heapC = dijkstra._hc || (dijkstra._hc = new Float64Array(N + 8));
  let hn = 0;
  const push = (c, i) => { let n = hn++; heapC[n] = c; heapI[n] = i; while (n > 0) { const p = (n - 1) >> 1; if (heapC[p] <= heapC[n]) break; const tc = heapC[p]; heapC[p] = heapC[n]; heapC[n] = tc; const ti = heapI[p]; heapI[p] = heapI[n]; heapI[n] = ti; n = p; } };
  const pop = () => { const topI = heapI[0], topC = heapC[0]; hn--; if (hn > 0) { heapC[0] = heapC[hn]; heapI[0] = heapI[hn]; let n = 0; for (;;) { const l = n * 2 + 1, r = l + 1; let m = n; if (l < hn && heapC[l] < heapC[m]) m = l; if (r < hn && heapC[r] < heapC[m]) m = r; if (m === n) break; const tc = heapC[m]; heapC[m] = heapC[n]; heapC[n] = tc; const ti = heapI[m]; heapI[m] = heapI[n]; heapI[n] = ti; n = m; } } return [topC, topI]; };
  for (const [tx, ty] of sources) {
    let best = -1, bd = 1e9;
    for (let dy = -3; dy <= 3; dy++) for (let dx = -3; dx <= 3; dx++) {
      const x = tx + dx, y = ty + dy;
      if (x >= 0 && y >= 0 && x < W && y < H && passGrid[idx(x, y)] && dx * dx + dy * dy < bd) { bd = dx * dx + dy * dy; best = idx(x, y); }
    }
    if (best >= 0) { d[best] = 0; push(0, best); }
  }
  while (hn > 0) {
    const [c, i] = pop();
    if (c > d[i]) continue;
    const tx = i % W, ty = (i / W) | 0;
    for (let k = 0; k < 8; k++) {
      const dx = [1,-1,0,0,1,1,-1,-1][k], dy = [0,0,1,-1,1,-1,1,-1][k];
      const nx = tx + dx, ny = ty + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const ni = idx(nx, ny);
      if (!passGrid[ni]) continue;
      if (dx !== 0 && dy !== 0 && (!passGrid[idx(tx + dx, ty)] || !passGrid[idx(tx, ty + dy)])) continue;
      const nc = c + costGrid[ni] * (dx !== 0 && dy !== 0 ? 1.4 : 1);
      if (nc < d[ni]) { d[ni] = nc; push(nc, ni); }
    }
  }
  return d;
}

// heading to follow a distance field downhill from (x,y); returns angle or null when at source
function fieldHeading(field, x, y) {
  let [tx, ty] = tileOf(x, y);
  let gx = tx, gy = ty;
  for (let step = 0; step < 3; step++) {
    let bestV = field[idx(tx, ty)], bx = tx, by = ty;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = tx + dx, ny = ty + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const v = field[idx(nx, ny)];
      if (v < bestV) { bestV = v; bx = nx; by = ny; }
    }
    if (bx === tx && by === ty) break;
    gx = bx; gy = by; tx = bx; ty = by;
  }
  if (gx === Math.floor(x / FP) && gy === Math.floor(y / FP)) return null;
  return angleTo(x, y, gx * FP + FP / 2, gy * FP + FP / 2);
}
function fieldDist(field, x, y) { const [tx, ty] = tileOf(x, y); return field[idx(clamp(tx, 0, W - 1), clamp(ty, 0, H - 1))]; }

// approximate line-of-sight for direct fire: ruins/buildings block; terrain height vs sight line; thick forest blocks
function losClear(u, tx2, ty2) {
  const spec = rules.units[u.kind];
  const d = dist(u.x, u.y, tx2, ty2);
  if (d < FP) return true;
  const steps = Math.min(40, Math.max(4, Math.round(d / FP * 1.5)));
  const [sx, sy] = tileOf(u.x, u.y); const [ex, ey] = tileOf(tx2, ty2);
  const h0 = (map.heights[idx(sx, sy)] || 0) + (spec.eyeHeight || 5);
  const h1 = (map.heights[idx(ex, ey)] || 0) + 2;
  let forest = 0;
  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const px = u.x + (tx2 - u.x) * t, py = u.y + (ty2 - u.y) * t;
    const [cx, cy] = tileOf(px, py);
    if (cx < 0 || cy < 0 || cx >= W || cy >= H) continue;
    const terr = map.terrain[idx(cx, cy)];
    if (terr === 6 || terr === 8) return false;
    if (terr === 1) { forest++; if (forest > 9) return false; }
    const lineH = h0 + (h1 - h0) * t;
    if ((map.heights[idx(cx, cy)] || 0) > lineH + 1) return false;
  }
  return true;
}

const KIND_VALUE = { missile: 1.25, artillery: 1.15, mbt: 1.05, apc: 0.95, scout: 0.85, engineer: 0.75, drone: 0.65 };

function predicted(c, dtTicks) { return [c.x + (c.vx || 0) * dtTicks, c.y + (c.vy || 0) * dtTicks]; }

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const nObj = (h.objectives || []).length;
    const pick = ["mbt", "mbt", "mbt"];
    let cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    if (cost > d.budget) { pick.splice(pick.indexOf("apc"), 1); pick.push("drone"); cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0); }
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side; W = map.width; H = map.height;
    memory = new Map(); minedAt = []; lastSmokeTick = -9999;
    buildGrids();
    spawnTile = map.spawns[side];
    spawnField = dijkstra([spawnTile]);
    objTiles = (h.objectives || []).map(o => tileOf(o.x, o.y));
    fields = objTiles.map(t => dijkstra([t]));
  },

  tick(o) {
    tickNow = o.tick;
    const units = [];
    const mine = o.units.filter(u => u.alive);
    // --- contact memory ---
    const seenNow = new Set();
    for (const c of o.contacts) {
      seenNow.add(c.id);
      const rad = (c.heading / FULL) * 2 * Math.PI;
      const vx = Math.cos(rad) * (c.speed || 0), vy = Math.sin(rad) * (c.speed || 0);
      const prev = memory.get(c.id);
      memory.set(c.id, { id: c.id, kind: c.kind, x: c.x, y: c.y, vx, vy, heading: c.heading, hpFrac: c.hpFrac, lastTick: tickNow, seenBy: c.seenBy });
      if (prev && tickNow > prev.lastTick) { /* velocity from heading/speed is authoritative */ }
    }
    for (const [id, m] of memory) if (tickNow - m.lastTick > 400) memory.delete(id);
    const contacts = [];
    for (const m of memory.values()) {
      m.age = tickNow - m.lastTick;
      m.px = m.x + m.vx * m.age; m.py = m.y + m.vy * m.age;
      m.visible = seenNow.has(m.id);
      contacts.push(m);
    }
    // squad focus target: the kill the whole squad should converge on
    let squadTarget = null, squadScore = -Infinity;
    for (const c of contacts) {
      if (!c.visible) continue;
      let inRange = 0;
      for (const f of mine) { const g = rules.units[f.kind].gun; if (g.mode === "direct" && dist(f.x, f.y, c.px, c.py) <= g.maxRange) inRange++; }
      const s = (KIND_VALUE[c.kind] ?? 0.7) * 2 - (c.hpFrac / FP) * 2.4 + inRange * 0.9;
      if (s > squadScore) { squadScore = s; squadTarget = c; }
    }
    const losCache = new Map();
    const los = (u, c) => {
      const k = u.id * 100000 + c.id;
      let v = losCache.get(k);
      if (v === undefined) { v = losClear(u, c.px, c.py); losCache.set(k, v); }
      return v;
    };

    // --- objective state ---
    const objs = (o.objectives || []).map((ob, i) => {
      const myIn = mine.filter(u => dist(u.x, u.y, ob.x, ob.y) <= ob.radius).length;
      const enNear = contacts.filter(c => c.age < 100 && dist(c.px, c.py, ob.x, ob.y) <= ob.radius + 8 * FP).length;
      return { ...ob, i, myIn, enNear };
    });

    // --- assignment: greedy by role priority ---
    const rolePrio = { apc: 0, mbt: 1, engineer: 2, missile: 3, artillery: 4, scout: 5, drone: 6 };
    const sorted = [...mine].sort((a, b) => (rolePrio[a.kind] ?? 9) - (rolePrio[b.kind] ?? 9));
    const assignedCount = objs.map(() => 0);
    const assignment = new Map();
    for (const u of sorted) {
      let bestI = -1, bestScore = -Infinity;
      for (const ob of objs) {
        const fd = fieldDist(fields[ob.i], u.x, u.y);
        if (!isFinite(fd)) continue;
        let s = ob.weight * 3000 - fd * 0.55;
        if (ob.owner === side && ob.state === "held") s -= 700;            // already ours: less urgent
        if (ob.enNear > 0) s += (u.kind === "mbt" || u.kind === "missile" || u.kind === "artillery") ? 500 : -500;
        s -= assignedCount[ob.i] * (u.kind === "scout" || u.kind === "drone" ? 1600 : 700); // spread
        if (u.kind === "apc") s += ob.weight * 900;
        if (s > bestScore) { bestScore = s; bestI = ob.i; }
      }
      assignment.set(u.id, bestI);
      if (bestI >= 0) assignedCount[bestI]++;
    }

    const scoreDiff = o.score[side] - o.score[1 - side];
    const ticksLeft = rules.maxTicks - tickNow;

    for (const u of mine) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const gun = spec.gun;
      const hpFrac = u.hp / u.maxHp;
      const myObjI = assignment.get(u.id);
      const myObj = myObjI >= 0 ? objs[myObjI] : null;

      // --- pick combat target (visible contacts preferred) ---
      let target = null, targetScore = -Infinity, targetDist = Infinity;
      for (const c of contacts) {
        if (c.age > 30) continue;
        const d = dist(u.x, u.y, c.px, c.py);
        let s = (KIND_VALUE[c.kind] ?? 0.7) + (1 - c.hpFrac / FP) * 1.6 - d / FP * 0.012;
        if (c.kind === "drone" && gun.mode === "direct" && !gun.antiAir) continue;
        if (c.kind === "drone" && gun.antiAir) s += 1.5;               // kill the spotter first
        if (squadTarget && c.id === squadTarget.id) s += 1.1;          // focus fire
        if (gun.mode === "direct" && d <= gun.maxRange && los(u, c)) s += 1.2;
        if (s > targetScore) { targetScore = s; target = c; targetDist = d; }
      }
      // nearest visible threat (for facing / kiting)
      let threat = null, threatDist = Infinity;
      for (const c of contacts) {
        if (!c.visible) continue;
        const d = dist(u.x, u.y, c.px, c.py);
        if (d < threatDist) { threatDist = d; threat = c; }
      }

      // --- decide movement goal ---
      let goalAngle = null;      // heading to drive
      let goalPoint = null;      // or a point to drive to (uses field of my objective as guide when far)
      let holdPosition = false;
      let desiredRange = null;   // keep this distance from target

      const inMyObj = myObj && dist(u.x, u.y, myObj.x, myObj.y) <= myObj.radius;
      const enemyHeldMyObj = myObj && myObj.owner === (1 - side);

      // dodge incoming artillery
      let dodge = null;
      for (const inc of o.incoming || []) {
        if (inc.ticks <= 22 && dist(u.x, u.y, inc.x, inc.y) <= 4.5 * FP) { dodge = inc; break; }
      }

      if (dodge && u.kind !== "drone") {
        const away = angleTo(dodge.x, dodge.y, u.x, u.y);
        const perp = (away + (u.id % 2 ? 1024 : -1024)) & (FULL - 1);
        goalAngle = perp;
        order.throttle = FP;
      } else if (u.kind === "drone") {
        // spot & capture: head to assigned objective, orbit away from anti-air threats
        let gx, gy;
        if (myObj) { gx = myObj.x; gy = myObj.y; } else { gx = map.width / 2 * FP; gy = map.height / 2 * FP; }
        if (threat && threatDist < 20 * FP) { gx = u.x * 2 - threat.px; gy = u.y * 2 - threat.py; }
        else if (myObj && inMyObj && myObj.enNear === 0) { holdPosition = true; }
        if (!holdPosition) goalPoint = [gx, gy];
      } else if (u.kind === "artillery") {
        // stay back: keep 30-50 tiles from target/objective, retreat if threatened
        const anchor = target ? [target.px, target.py] : myObj ? [myObj.x, myObj.y] : null;
        if (threat && threatDist < 16 * FP) goalPoint = [u.x * 2 - threat.px, u.y * 2 - threat.py];
        else if (anchor) {
          const d = dist(u.x, u.y, anchor[0], anchor[1]) / FP;
          if (d > 52) goalPoint = anchor;
          else if (d < 26) goalPoint = [u.x * 2 - anchor[0], u.y * 2 - anchor[1]];
          else holdPosition = true;
        }
      } else {
        // ground combat units
        const retreating = hpFrac < 0.28 && threat && threatDist < 26 * FP && !(inMyObj && scoreDiff > 0 && ticksLeft < 600);
        if (retreating) {
          goalAngle = fieldHeading(spawnField, u.x, u.y);
          if (goalAngle === null) holdPosition = true;
        } else if (target && targetDist <= (gun.maxRange || 0) * 1.15 && gun.mode === "direct" && u.ammo !== 0) {
          // engage: range management
          if (u.kind === "mbt") desiredRange = target.kind === "mbt" ? 27 * FP : 21 * FP;
          else if (u.kind === "scout") desiredRange = (target.kind === "mbt" || target.kind === "missile") ? 17 * FP : 12 * FP;
          else if (u.kind === "apc") desiredRange = 12 * FP;
          else if (u.kind === "missile") desiredRange = 26 * FP;
          else desiredRange = 10 * FP;
          if (inMyObj && !enemyHeldMyObj) {
            // holding a point: stay inside, small adjustments only
            if (targetDist < desiredRange * 0.55) goalPoint = [u.x * 2 - target.px, u.y * 2 - target.py];
            else holdPosition = true;
          } else if (targetDist > desiredRange + 3 * FP) {
            goalPoint = [target.px, target.py];
          } else if (targetDist < desiredRange - 4 * FP) {
            goalPoint = [u.x * 2 - target.px, u.y * 2 - target.py];
          } else {
            holdPosition = true;
          }
          // anti-air units chase the enemy drone spotter
          if (target.kind === "drone" && gun.antiAir && targetDist > gun.maxRange * 0.85) { goalPoint = [target.px, target.py]; holdPosition = false; }
          // scout flanking an MBT: aim for its rear quadrant
          if (u.kind === "scout" && target.kind === "mbt" && targetDist < 32 * FP && hpFrac > 0.5) {
            const rear = ((target.heading + 2048) & (FULL - 1)) / FULL * 2 * Math.PI;
            const fx = target.px + Math.cos(rear) * 11 * FP, fy = target.py + Math.sin(rear) * 11 * FP;
            const [ftx, fty] = tileOf(fx, fy);
            if (passableTile(ftx, fty)) { goalPoint = [fx, fy]; holdPosition = false; }
          }
        } else if (myObj) {
          if (inMyObj) {
            // spread inside the radius so one splash cannot hit everyone
            const slot = (u.id % 4);
            const ang = slot * (FULL / 4) + 300;
            const rad = (ang / FULL) * 2 * Math.PI;
            const px = myObj.x + Math.cos(rad) * myObj.radius * 0.45, py = myObj.y + Math.sin(rad) * myObj.radius * 0.45;
            if (dist(u.x, u.y, px, py) > 2 * FP) goalPoint = [px, py]; else holdPosition = true;
            // reposition occasionally to spoil artillery aim
            if (tickNow % 240 === (u.id * 37) % 240 && myObj.enNear > 0) goalPoint = [myObj.x + (u.id % 2 ? 1 : -1) * myObj.radius * 0.4, myObj.y + (u.id % 3 - 1) * myObj.radius * 0.4];
          } else {
            goalAngle = fieldHeading(fields[myObj.i], u.x, u.y);
            if (goalAngle === null) goalPoint = [myObj.x, myObj.y];
          }
        }
      }

      // --- translate goal to steering ---
      if (o.canMove) {
        let want = null;
        if (goalAngle !== null && goalAngle !== undefined) want = goalAngle;
        else if (goalPoint) {
          // far goals: follow my objective field if the point is near it, else direct with obstacle fan
          const dGoal = dist(u.x, u.y, goalPoint[0], goalPoint[1]);
          if (myObj && dGoal > 6 * FP && dist(goalPoint[0], goalPoint[1], myObj.x, myObj.y) < 20 * FP) {
            want = fieldHeading(fields[myObj.i], u.x, u.y);
          }
          if (want === null || want === undefined) {
            want = angleTo(u.x, u.y, goalPoint[0], goalPoint[1]);
            if (u.kind !== "drone") {
              const offsets = [0, 256, -256, 512, -512, 1024, -1024, 1536, -1536];
              for (const off of offsets) {
                const a = (want + off) & (FULL - 1);
                const rad = (a / FULL) * 2 * Math.PI;
                const fx2 = u.x + Math.cos(rad) * FP * 1.7, fy2 = u.y + Math.sin(rad) * FP * 1.7;
                const [px, py] = tileOf(fx2, fy2);
                const [lx, ly] = tileOf(fx2 + Math.cos(rad + Math.PI / 2) * FP * 0.55, fy2 + Math.sin(rad + Math.PI / 2) * FP * 0.55);
                const [rx, ry] = tileOf(fx2 - Math.cos(rad + Math.PI / 2) * FP * 0.55, fy2 - Math.sin(rad + Math.PI / 2) * FP * 0.55);
                if (passableTile(px, py) && passableTile(lx, ly) && passableTile(rx, ry)) { want = a; break; }
              }
            }
          }
        }
        // separation from friendly units
        if (want !== null && want !== undefined && u.kind !== "drone") {
          for (const f of mine) {
            if (f.id === u.id || f.kind === "drone") continue;
            const d = dist(u.x, u.y, f.x, f.y);
            if (d < 2.0 * FP && d > 0 && !u.blocked) {
              const away = angleTo(f.x, f.y, u.x, u.y);
              want = (want + Math.round(angDiff(want, away) * 0.35)) & (FULL - 1);
            }
          }
        }
        if (want !== null && want !== undefined) {
          const d = angDiff(u.heading, want);
          order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
          order.throttle = order.throttle ?? (Math.abs(d) > 640 ? Math.round(FP * 0.25) : Math.abs(d) > 256 ? Math.round(FP * 0.6) : FP);
          if (u.blocked) {
            order.throttle = -Math.round(FP * 0.7);
            const fh = myObj ? fieldHeading(fields[myObj.i], u.x, u.y) : null;
            const bd = fh !== null && fh !== undefined ? angDiff(u.heading, fh) : (u.id % 2 ? 1024 : -1024);
            order.steer = clamp(Math.round((bd / spec.turnRate) * FP), -FP, FP) || (u.id % 2 ? FP : -FP);
          }
        } else if (holdPosition) {
          // face the threat with the hull (front armor) while holding
          if (threat && threatDist < 34 * FP && u.kind !== "drone") {
            const d = angDiff(u.heading, angleTo(u.x, u.y, threat.px, threat.py));
            order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
          }
          order.throttle = 0;
        }
      }

      // --- weapons ---
      if (gun.mode === "direct" && target) {
        const travel = gun.shellSpeed > 0 ? targetDist / gun.shellSpeed : 0;
        const [ax, ay] = predicted(target, target.age + travel);
        order.aimAt = [Math.round(ax), Math.round(ay)];
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, ax, ay))) <= Math.max(gun.aimTolerance, 14);
        const inRange = targetDist <= gun.maxRange;
        const clear = inRange && los(u, target);
        const speedFrac = Math.abs(u.speed || 0) / spec.maxSpeed;
        if (u.kind !== "missile" && inRange && clear && u.reload <= 26 && targetDist > 8 * FP) {
          order.throttle = 0; order.steer = 0; // settle: move dispersion ruins moving shots
        }
        const tgtSpeed = Math.hypot(target.vx, target.vy) / FP * 20;
        const wasteful = u.kind === "mbt" && tgtSpeed > 3 && targetDist > 24 * FP && target.hpFrac > FP * 0.5 && u.ammo >= 0 && u.ammo <= 8;
        if (u.reload === 0 && aimed && clear && !wasteful) {
          if (u.kind === "missile") {
            // lock-on handled below
          } else if (speedFrac > 0.12 && targetDist > 9 * FP && (gun.moveDispersion || 0) > 0) {
            order.throttle = 0; order.steer = 0;
          } else {
            order.fire = true; order.steer = 0;
          }
        }
      }
      if (u.kind === "missile") {
        // lock the highest-value visible contact, every tick
        let lt = null, ls = -Infinity;
        for (const c of contacts) {
          if (!c.visible) continue;
          const d = dist(u.x, u.y, c.px, c.py);
          if (d < gun.minRange * 0.8 || d > gun.maxRange * 1.1) continue;
          const s = (KIND_VALUE[c.kind] ?? 0.7) + (1 - c.hpFrac / FP) - d / FP * 0.01;
          if (s > ls) { ls = s; lt = c; }
        }
        if (lt) {
          order.target = lt.id;
          order.aimAt = [Math.round(lt.px), Math.round(lt.py)];
          if (u.reload === 0 && u.lockTarget === lt.id && u.lockTicks >= (gun.lockTicks || 50) && u.ammo !== 0) order.fire = true;
        }
      }
      if (gun.mode === "indirect") {
        // artillery: fire at clusters, stationary memory targets, or enemy-held objectives
        let aim = null, aimScore = -Infinity;
        const consider = (x, y, base) => {
          const d = dist(u.x, u.y, x, y);
          if (d < gun.minRange + FP || d > gun.maxRange - FP) return;
          let s = base;
          for (const f of mine) if (dist(f.x, f.y, x, y) <= gun.splash + FP) s -= 100; // never splash our own
          if (s > aimScore) { aimScore = s; aim = [x, y]; }
        };
        for (const c of contacts) {
          if (c.age > 160) continue;
          const flight = 40 + dist(u.x, u.y, c.px, c.py) / FP;
          const [px, py] = predicted(c, c.age + flight);
          const speedTiles = Math.hypot(c.vx, c.vy) / FP * 20;
          let s = (KIND_VALUE[c.kind] ?? 0.7) * 10 - speedTiles * 2.2;
          for (const c2 of contacts) if (c2.id !== c.id && dist(px, py, c2.px, c2.py) <= gun.splash) s += 6;
          consider(px, py, s);
        }
        for (const ob of objs) if (ob.owner === (1 - side) || ob.enNear >= 2) consider(ob.x, ob.y, 7);
        if (aim && u.reload === 0 && u.ammo !== 0 && aimScore > 0) order.fire = [Math.round(aim[0]), Math.round(aim[1])];
        // secondary MG vs close enemies
        if (spec.secondary && threat && threatDist <= spec.secondary.maxRange && u.reload2 === 0) {
          order.aimAt = [Math.round(threat.px), Math.round(threat.py)];
          if (!order.fire) order.fire = true;
        }
      }
      if (spec.secondary && gun.mode === "none" && threat && threatDist <= spec.secondary.maxRange && u.reload2 === 0) {
        // engineer MG fires along hull; steer already faces threat when holding
        order.fire = true;
      }

      // --- engineer abilities ---
      if (u.kind === "engineer" && u.charges) {
        const nearObj = myObj && dist(u.x, u.y, myObj.x, myObj.y) <= myObj.radius + 3 * FP;
        if (u.charges.smoke > 0 && tickNow - lastSmokeTick > 320 && threat && threatDist < 22 * FP && (inMyObj || (myObj && myObj.enNear >= 2))) {
          order.ability = "smoke"; lastSmokeTick = tickNow;
        } else if (u.charges.mine > 0 && nearObj && !threat) {
          const [tx, ty] = tileOf(u.x, u.y);
          if (!minedAt.some(([mx, my]) => Math.abs(mx - tx) + Math.abs(my - ty) < 5)) {
            order.ability = "mine"; minedAt.push([tx, ty]);
          }
        }
      }

      units.push(order);
    }
    return { units };
  },
};
