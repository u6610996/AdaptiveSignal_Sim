// ═══════════════════════════════════════════════════════════════════════════════
//  ABAC Adaptive Traffic Signal — p5.js Demo
//  Left-hand traffic (Thailand) · T-intersection
//  p5.js coordinate system: y=0 at TOP, y increases DOWNWARD
// ═══════════════════════════════════════════════════════════════════════════════

// ── Geometry ──────────────────────────────────────────────────────────────────
const W = 800, H = 480;
const CX = 400, CY = 225;
const ROAD_W = 55, LANE_W = 30;

const BOX_L = CX - LANE_W;        // 370
const BOX_R = CX + LANE_W;        // 430
const BOX_T = CY - ROAD_W;        // 170  north (top) edge of highway
const BOX_B = CY + ROAD_W;        // 280  south (bottom) edge of highway

// Left-hand traffic: north lane (smaller y) = east →, south lane (larger y) = west ←
const LANE_A_Y = CY - LANE_W / 2 - 4;  // 206  north/upper  (east →)
const LANE_B_Y = CY + LANE_W / 2 + 4;  // 244  south/lower  (west ←)
const LANE_C_EXIT  = CX - LANE_W / 2;  // 385  west lane    (ABAC exit, going up = −y)
const LANE_C_ENTRY = CX + LANE_W / 2;  // 415  east lane    (ABAC entry, going down = +y)

const STOP_A_X = BOX_L;   // 370
const STOP_B_X = BOX_R;   // 430
const STOP_C_Y = BOX_B;   // 280  Lane C stops at south edge of highway

const SPAWN_A_X = 20;
const SPAWN_B_X = W - 20;
const SPAWN_C_Y = H - 22;  // 458  near bottom (ABAC side)

// ── Bezier turn paths ─────────────────────────────────────────────────────────
// Tangent property: P1 shares x with P0 (pure −y entry) and y with P2 (pure ±x exit)

// Lane C going up (−y) → turns left(west) into Lane B, or right(east) into Lane A
const TC_L = [{x:LANE_C_EXIT,y:BOX_B-3},{x:LANE_C_EXIT,y:LANE_B_Y},{x:BOX_L-50,y:LANE_B_Y}];
const TC_R = [{x:LANE_C_EXIT,y:BOX_B-3},{x:LANE_C_EXIT,y:LANE_A_Y},{x:BOX_R+50,y:LANE_A_Y}];

// Lane A (east →) turns right → south (+y) into ABAC entry lane
const TA_D = [{x:BOX_L+3,y:LANE_A_Y},{x:LANE_C_ENTRY,y:LANE_A_Y},{x:LANE_C_ENTRY,y:BOX_B+55}];
// Lane B (west ←) turns left  → south (+y) into ABAC entry lane
const TB_D = [{x:BOX_R-3,y:LANE_B_Y},{x:LANE_C_ENTRY,y:LANE_B_Y},{x:LANE_C_ENTRY,y:BOX_B+55}];

// ── Signal / IDM parameters ───────────────────────────────────────────────────
const G_MIN_DEF = 8, G_MAX_DEF = 45;
const ALL_RED_DUR = 2, MAX_WAIT = 3, DT = 0.05;
const IDM_S0 = 8, IDM_B = 30;

const VT_WEIGHTS = [0.65, 0.25, 0.10];
const VT_SIZE  = {car:[18,10], motorcycle:[12,6], truck:[28,12]};
const VT_COLOR = {car:'#4A90D9', motorcycle:'#F5A623', truck:'#D0021B'};
const SIG_LANES = ['A','B','C'];

// ── Mutable state (exposed globally for HTML sliders) ─────────────────────────
let simSpeed = 2, simTime = 0, _uid = 0;
let waitLog  = {A:[],B:[],C:[],D:[]};
let lanes, sig;

function initState() {
  lanes = {
    A: mkLane('A', 'right',       0.25),
    B: mkLane('B', 'left',        0.18),
    C: mkLane('C', 'up_screen',   0.35),
    D: mkLane('D', 'down_screen', 0.00),   // ABAC entry: no signal, receives transfers
  };
  sig = {
    order: ['A','B','C'], idx: 0,
    timer: 18, greenDur: 18,
    allRed: false, arTimer: 0,
    adaptive: true,
    gMin: G_MIN_DEF, gMax: G_MAX_DEF,
    phase(){ return this.order[this.idx]; },
    green(id){ return !this.allRed && this.phase() === id; }
  };
  simTime = 0;
  waitLog = {A:[],B:[],C:[],D:[]};
}

function mkLane(id, dir, lam) {
  return { id, dir, lam, waitCycles:0, nextSpawn:0, greenTime:18, cars:[] };
}

// ── Bezier helpers ────────────────────────────────────────────────────────────
function bz(p0, p1, p2, t) {
  const u = 1 - t;
  return { x: u*u*p0.x + 2*u*t*p1.x + t*t*p2.x,
           y: u*u*p0.y + 2*u*t*p1.y + t*t*p2.y };
}
function bzT(p0, p1, p2, t) {
  const u = 1 - t;
  return { x: 2*u*(p1.x-p0.x) + 2*t*(p2.x-p1.x),
           y: 2*u*(p1.y-p0.y) + 2*t*(p2.y-p1.y) };
}
function bzLen(p0, p1, p2, n=24) {
  let prev = p0, tot = 0;
  for (let i = 1; i <= n; i++) {
    const c = bz(p0, p1, p2, i/n);
    tot += Math.hypot(c.x-prev.x, c.y-prev.y);
    prev = c;
  }
  return tot;
}

// ── Signal controller ─────────────────────────────────────────────────────────
function qCount(lane) {
  return lane.cars.filter(c => ['waiting','approaching','reacting'].includes(c.state) && !c.turning).length;
}
function calcOrder() {
  const f = SIG_LANES.filter(l => lanes[l].waitCycles >= MAX_WAIT);
  const n = SIG_LANES.filter(l => !f.includes(l))
                     .sort((a,b) => qCount(lanes[b]) - qCount(lanes[a]));
  return [...f, ...n];
}
function calcGreen(id) {
  const tot = SIG_LANES.reduce((s,l) => s + qCount(lanes[l]), 0);
  if (!tot) return sig.gMin;
  return Math.max(sig.gMin, Math.min(sig.gMax,
    sig.gMin + (sig.gMax - sig.gMin) * qCount(lanes[id]) / tot));
}
function signalTick(dt) {
  if (sig.allRed) {
    sig.arTimer -= dt;
    if (sig.arTimer <= 0) {
      sig.allRed = false; sig.idx++;
      if (sig.idx >= sig.order.length) {
        SIG_LANES.forEach(l => lanes[l].waitCycles++);
        sig.order = sig.adaptive ? calcOrder() : ['A','B','C'];
        SIG_LANES.forEach(l => {
          lanes[l].greenTime = sig.adaptive ? calcGreen(l) : (sig.gMin + sig.gMax) / 2;
        });
        sig.idx = 0;
      }
      const cur = sig.phase();
      if (cur) lanes[cur].waitCycles = 0;
      sig.greenDur = sig.adaptive ? calcGreen(cur) : (sig.gMin + sig.gMax) / 2;
      sig.timer = sig.greenDur;
    }
    return;
  }
  sig.timer -= dt;
  if (sig.timer <= 0) { sig.allRed = true; sig.arTimer = ALL_RED_DUR; }
}

// ── IDM gap function ──────────────────────────────────────────────────────────
function getGap(car, lane) {
  const d = lane.dir, grn = sig.green(car.laneId);

  // Front bumper position
  let front;
  if      (d === 'right')      front = car.x + car.w / 2;
  else if (d === 'left')       front = car.x - car.w / 2;
  else if (d === 'up_screen')  front = car.y - car.h / 2;  // up = −y, front = top
  else                         front = car.y + car.h / 2;  // down = +y, front = bottom

  const oth = lane.cars.filter(c => !c.turning && c.id !== car.id);
  let leader = null, lgap = Infinity;

  if (d === 'right') {
    const cs = oth.filter(c => c.x > car.x).sort((a,b) => a.x - b.x);
    if (cs.length) { leader = cs[0]; lgap = (leader.x - leader.w/2) - front; }
  } else if (d === 'left') {
    const cs = oth.filter(c => c.x < car.x).sort((a,b) => b.x - a.x);
    if (cs.length) { leader = cs[0]; lgap = front - (leader.x + leader.w/2); }
  } else if (d === 'up_screen') {
    // ahead = smaller y; closest = largest y still < car.y
    const cs = oth.filter(c => c.y < car.y).sort((a,b) => b.y - a.y);
    if (cs.length) { leader = cs[0]; lgap = front - (leader.y + leader.h/2); }
  } else {
    // down_screen: ahead = larger y; closest = smallest y still > car.y
    const cs = oth.filter(c => c.y > car.y).sort((a,b) => a.y - b.y);
    if (cs.length) { leader = cs[0]; lgap = (leader.y - leader.h/2) - front; }
  }

  // Stop gap (only for signal-controlled directions)
  let sgap = Infinity;
  if (!grn) {
    if      (d === 'right')     sgap = STOP_A_X - front;
    else if (d === 'left')      sgap = front - STOP_B_X;
    else if (d === 'up_screen') sgap = front - STOP_C_Y;  // positive when below stop line
  }

  if (sgap <= Math.max(lgap, 0)) return { gap: Math.max(0, sgap), leader: null };
  return { gap: Math.max(0, lgap), leader };
}

function idmAccel(car, gap, leader) {
  const v=car.speed, v0=car.vMax, a=car.aMax, b=IDM_B;
  const T=car.rxn*0.5, s0=IDM_S0+car.w*0.3;
  const dv = v - (leader ? leader.speed : 0);
  const ss = s0 + Math.max(0, v*T + v*dv / (2*Math.sqrt(a*b)));
  const g = Math.max(gap, 0.1);
  return Math.min(a, Math.max(-b*2, a*(1 - Math.pow(v/v0,4) - Math.pow(ss/g,2))));
}

// ── Car factory ───────────────────────────────────────────────────────────────
function spawnCar(lid) {
  let r = Math.random(), cum = 0, vt = 'car';
  const vtypes = ['car','motorcycle','truck'];
  for (let i = 0; i < vtypes.length; i++) {
    cum += VT_WEIGHTS[i];
    if (r < cum) { vt = vtypes[i]; break; }
  }
  const [w,h] = VT_SIZE[vt];
  const rxn = 0.8 + Math.random() * 1.7;
  const agg = 0.3 + Math.random() * 0.7;
  const vr = {car:[60,100], motorcycle:[70,120], truck:[40,70]}[vt];
  const vMax = vr[0] + Math.random()*(vr[1]-vr[0]);

  let x, y, td, ang;
  if      (lid === 'A') { x=SPAWN_A_X; y=LANE_A_Y; td=Math.random()<0.25?'abac':''; ang=0;   }
  else if (lid === 'B') { x=SPAWN_B_X; y=LANE_B_Y; td=Math.random()<0.25?'abac':''; ang=180; }
  else                  { x=LANE_C_EXIT; y=SPAWN_C_Y; td=Math.random()<0.5?'left':'right'; ang=-90; }

  return { id:++_uid, laneId:lid, x, y,
           speed: 20 + Math.random()*25, vMax, aMax: 30+agg*30, rxn,
           w, h, color: VT_COLOR[vt],
           state: 'approaching', reactTimer: 0, waitTime: 0,
           turnDir: td, turning: false, turnT: 0, turnLen: 100, renderAngle: ang };
}

// ── Spawner ───────────────────────────────────────────────────────────────────
function spawnerTick(dt) {
  for (const lane of Object.values(lanes)) {
    lane.nextSpawn -= dt;
    if (lane.nextSpawn <= 0 && lane.lam > 0) {
      const c = spawnCar(lane.id);
      const occ =
        (lane.dir==='right'      && lane.cars.some(o => Math.abs(o.x-SPAWN_A_X)<45)) ||
        (lane.dir==='left'       && lane.cars.some(o => Math.abs(o.x-SPAWN_B_X)<45)) ||
        (lane.dir==='up_screen'  && lane.cars.some(o => Math.abs(o.y-SPAWN_C_Y)<45));
      if (!occ) lane.cars.push(c);
      lane.nextSpawn = -Math.log(Math.random()) / lane.lam;
    }
  }
}

// ── Physics ───────────────────────────────────────────────────────────────────
function logExit(lid, car) {
  waitLog[lid].push(car.waitTime);
  if (waitLog[lid].length > 300) waitLog[lid].shift();
}
function avgWait(lid) {
  const a = waitLog[lid];
  return a.length ? a.reduce((s,v)=>s+v,0)/a.length : 0;
}

function physicsTick(dt) {
  const transfers = [], removes = [];

  for (const lane of Object.values(lanes)) {
    const d = lane.dir;
    for (const car of lane.cars) {

      // ── Bezier turn ─────────────────────────────────────────────────────────
      if (car.turning) {
        let pts;
        if      (car.turnDir==='left')                      pts = TC_L;
        else if (car.turnDir==='right')                     pts = TC_R;
        else if (car.turnDir==='abac' && car.laneId==='A')  pts = TA_D;
        else                                                pts = TB_D;

        car.turnT = Math.min(1, car.turnT + car.speed*dt / Math.max(car.turnLen, 1));
        const pos = bz(pts[0], pts[1], pts[2], car.turnT);
        car.x = pos.x; car.y = pos.y;
        const tg = bzT(pts[0], pts[1], pts[2], car.turnT);
        if (Math.abs(tg.x)+Math.abs(tg.y) > 0.01)
          car.renderAngle = Math.atan2(tg.y, tg.x) * 180 / Math.PI;

        if (car.turnT >= 1) {
          car.turning = false;
          if      (car.turnDir==='left')  { car.renderAngle=180; transfers.push([lane.id,car,'B',pos.x,LANE_B_Y]); }
          else if (car.turnDir==='right') { car.renderAngle=0;   transfers.push([lane.id,car,'A',pos.x,LANE_A_Y]); }
          else                            { car.renderAngle=90;  transfers.push([lane.id,car,'D',LANE_C_ENTRY,pos.y]); }
        }
        continue;
      }

      // ── Wait & reaction ──────────────────────────────────────────────────────
      if (car.state === 'waiting') car.waitTime += dt;
      if (car.state === 'reacting') {
        car.reactTimer -= dt;
        if (car.reactTimer <= 0) car.state = 'moving';
        continue;
      }
      if (car.state === 'waiting' && sig.green(lane.id)) {
        car.state = 'reacting'; car.reactTimer = car.rxn; continue;
      }

      // ── IDM ─────────────────────────────────────────────────────────────────
      const { gap, leader } = getGap(car, lane);
      car.speed = Math.max(0, car.speed + idmAccel(car, gap, leader) * dt);

      // ── Hard stop at red ─────────────────────────────────────────────────────
      if (!sig.green(lane.id)) {
        if (d==='right'     && car.x+car.w/2 >= STOP_A_X-1) {
          car.speed=0; car.x=STOP_A_X-car.w/2-1; car.state='waiting'; continue;
        }
        if (d==='left'      && car.x-car.w/2 <= STOP_B_X+1) {
          car.speed=0; car.x=STOP_B_X+car.w/2+1; car.state='waiting'; continue;
        }
        if (d==='up_screen' && car.y-car.h/2 <= STOP_C_Y+1) {
          car.speed=0; car.y=STOP_C_Y+car.h/2+1; car.state='waiting'; continue;
        }
      }

      // ── Turn triggers ────────────────────────────────────────────────────────
      const mov = ['moving','approaching'].includes(car.state);
      if (d==='up_screen' && car.turnDir && !car.turning && mov && car.y-car.h/2 <= STOP_C_Y+1) {
        const pts = car.turnDir==='left' ? TC_L : TC_R;
        car.turnLen=bzLen(pts[0],pts[1],pts[2]); car.turnT=0;
        car.turning=true; car.state='moving'; car.speed=Math.min(car.speed,35); continue;
      }
      if (d==='right' && car.turnDir==='abac' && !car.turning && mov && car.x+car.w/2 >= STOP_A_X-1) {
        car.turnLen=bzLen(TA_D[0],TA_D[1],TA_D[2]); car.turnT=0;
        car.turning=true; car.state='moving'; car.speed=Math.min(car.speed,35); continue;
      }
      if (d==='left' && car.turnDir==='abac' && !car.turning && mov && car.x-car.w/2 <= STOP_B_X+1) {
        car.turnLen=bzLen(TB_D[0],TB_D[1],TB_D[2]); car.turnT=0;
        car.turning=true; car.state='moving'; car.speed=Math.min(car.speed,35); continue;
      }

      // ── Straight movement ────────────────────────────────────────────────────
      if (mov) {
        if      (d==='right')       { car.x+=car.speed*dt; car.renderAngle=0;   }
        else if (d==='left')        { car.x-=car.speed*dt; car.renderAngle=180; }
        else if (d==='up_screen')   { car.y-=car.speed*dt; car.renderAngle=-90; }
        else if (d==='down_screen') { car.y+=car.speed*dt; car.renderAngle=90;  }
      }

      // ── Exit ─────────────────────────────────────────────────────────────────
      if      (d==='right'      && car.x > W+50)           removes.push([lane.id,car]);
      else if (d==='left'       && car.x < -50)             removes.push([lane.id,car]);
      else if (d==='up_screen'  && car.y < BOX_T-5 && !car.turning) removes.push([lane.id,car]);
      else if (d==='down_screen'&& car.y > H+20)            removes.push([lane.id,car]);
    }
  }

  // Apply transfers
  for (const [old, car, nid, nx, ny] of transfers) {
    const i = lanes[old].cars.indexOf(car);
    if (i>=0) { lanes[old].cars.splice(i,1); logExit(old,car); }
    car.laneId=nid; car.x=nx; car.y=ny; car.state='moving';
    lanes[nid].cars.push(car);
  }
  // Apply removes
  for (const [lid,car] of removes) {
    const i = lanes[lid].cars.indexOf(car);
    if (i>=0) { lanes[lid].cars.splice(i,1); logExit(lid,car); }
  }
  // Cleanup A/B/D stragglers after transfer
  for (const lane of Object.values(lanes)) {
    const gone = lane.cars.filter(c =>
      (lane.dir==='right'      && c.x > W+50) ||
      (lane.dir==='left'       && c.x < -50)  ||
      (lane.dir==='down_screen'&& c.y > H+20));
    gone.forEach(c => {
      const i=lane.cars.indexOf(c);
      if (i>=0){ lane.cars.splice(i,1); logExit(lane.id,c); }
    });
  }
}

// ── Drawing ───────────────────────────────────────────────────────────────────
let roadBuf;

function buildRoad() {
  roadBuf = createGraphics(W, H);
  const g = roadBuf;
  g.noStroke();

  // Highway
  g.fill('#3a3a3a');
  g.rect(0, BOX_T, W, ROAD_W*2);

  // ABAC vertical road (below highway)
  g.rect(BOX_L, BOX_B, LANE_W*2, H-BOX_B);

  // Intersection box
  g.fill('#454555');
  g.rect(BOX_L, BOX_T, LANE_W*2, ROAD_W*2);

  // Yellow centre dashes — highway (skip intersection)
  g.fill('#f1c40f');
  for (let x=8; x<W; x+=20) {
    if (x>=BOX_L && x<BOX_R) continue;
    g.rect(x, CY-2, 12, 4);
  }
  // White edge dashes — highway
  g.fill(255,255,255,120);
  for (let x=8; x<W; x+=20) {
    if (x>=BOX_L && x<BOX_R) continue;
    g.rect(x, BOX_T+2, 12, 3);
    g.rect(x, BOX_B-5, 12, 3);
  }
  // Yellow centre dashes — ABAC road
  g.fill('#f1c40f');
  for (let y=BOX_B+10; y<H-40; y+=20) g.rect(CX-2, y, 4, 12);
  // White edge dashes — ABAC road
  g.fill(255,255,255,120);
  for (let y=BOX_B+10; y<H-40; y+=20) {
    g.rect(BOX_L+2, y, 3, 12);
    g.rect(BOX_R-5, y, 3, 12);
  }

  // Stop lines
  g.fill(255);
  g.rect(STOP_A_X-3, BOX_T, 4, ROAD_W);        // Lane A: north half
  g.rect(STOP_B_X-1, CY,    4, ROAD_W);         // Lane B: south half
  g.rect(BOX_L, STOP_C_Y-1, LANE_W, 4);         // Lane C: west half

  // ABAC campus box
  g.fill(26,58,90,210); g.rect(BOX_L-2, H-52, LANE_W*2+4, 46, 4);
  g.fill('#7fb3d3'); g.textSize(9); g.textAlign(g.CENTER, g.CENTER);
  g.textFont('Courier New');
  g.text('ABAC Campus', CX, H-29);

  // Direction labels on ABAC road
  g.textSize(9.5);
  g.fill('#F5A623'); g.text('EXIT ↑', LANE_C_EXIT,  BOX_B+22);
  g.fill('#aaaaaa'); g.text('ENTER ↓', LANE_C_ENTRY, BOX_B+22);

  // Highway lane labels
  g.textAlign(g.LEFT, g.CENTER);
  g.fill('#4A90D9'); g.textSize(9);
  g.text('A → East', 28, LANE_A_Y);
  g.textAlign(g.RIGHT, g.CENTER);
  g.fill('#7ED321');
  g.text('West ← B', W-28, LANE_B_Y);
  g.textAlign(g.RIGHT, g.BOTTOM);
  g.fill('#555'); g.textSize(8);
  g.text('Bangna-Trat Highway', W-8, BOX_T-3);
}

// Traffic light positions (driver's left side)
const TL = {
  A: {x: STOP_A_X-22, y: LANE_A_Y-22},   // above Lane A (north)
  B: {x: STOP_B_X+22, y: LANE_B_Y+22},   // below Lane B (south)
  C: {x: BOX_L-16,    y: BOX_B+16 },     // west of ABAC exit lane
};

function drawLights() {
  noStroke();
  for (const id of ['A','B','C']) {
    const {x,y} = TL[id];
    fill('#1a1a1a'); ellipse(x, y, 22, 22);
    fill(sig.green(id) ? '#2ecc71' : '#e74c3c');
    ellipse(x, y, 14, 14);
  }
}

function drawCars() {
  for (const lane of Object.values(lanes)) {
    for (const car of lane.cars) {
      const ang = car.renderAngle * Math.PI / 180;
      const sv  = Math.abs(Math.sin(ang));
      const dw  = car.w*(1-sv) + car.h*sv;
      const dh  = car.h*(1-sv) + car.w*sv;

      // Body
      fill(car.color); stroke(255); strokeWeight(0.6);
      rect(car.x-dw/2, car.y-dh/2, dw, dh, 2);

      // Brake glow (red at rear)
      const vr = car.speed / Math.max(car.vMax, 1);
      if (car.state==='waiting' || (vr<0.25 && !car.turning)) {
        const a = car.speed===0 ? 220 : 110;
        fill(255, 55, 55, a); noStroke();
        const ca=Math.cos(ang), sa=Math.sin(ang);
        const rx = car.x - ca*(dw/2+2);
        const ry = car.y - sa*(dh/2+2);
        const bw = Math.max(dw, dh)*0.65;
        rect(rx-bw/2, ry-2, bw, 4, 1);
      }
    }
  }
}

function drawHUD() {
  const qa=qCount(lanes.A), qb=qCount(lanes.B), qc=qCount(lanes.C);
  const ga=lanes.A.greenTime.toFixed(1);
  const gb=lanes.B.greenTime.toFixed(1);
  const gc=lanes.C.greenTime.toFixed(1);

  textFont('Courier New'); noStroke();

  // Top-left info
  fill(255,255,255,220); textSize(9.5); textAlign(LEFT, TOP);
  text(`Queue  A:${qa}  B:${qb}  C:${qc}`, 8, 8);
  text(`Green  A:${ga}s  B:${gb}s  C:${gc}s`, 8, 22);
  text(`Mode: ${sig.adaptive?'ADAPTIVE':'FIXED'}   t=${simTime.toFixed(0)}s`, 8, 36);

  // Top-right wait log
  fill(170); textAlign(RIGHT, TOP); textSize(9);
  text(`Avg wait (cleared)\nA:${avgWait('A').toFixed(1)}s  B:${avgWait('B').toFixed(1)}s  C:${avgWait('C').toFixed(1)}s`, W-8, 8);

  // Centre phase display
  textAlign(CENTER, TOP); textSize(17);
  if (sig.allRed) {
    fill('#e74c3c');
    text(`ALL-RED  ${sig.arTimer.toFixed(1)}s`, W/2, 8);
  } else {
    const cp  = sig.phase();
    const col = {A:'#4A90D9', B:'#7ED321', C:'#F5A623'}[cp] || '#fff';
    fill(col);
    text(`Lane ${cp} GREEN  ${sig.timer.toFixed(1)}s`, W/2, 8);
  }
}

// ── p5.js entry points ────────────────────────────────────────────────────────
function setup() {
  const cnv = createCanvas(W, H);
  cnv.parent('canvas-wrap');
  frameRate(20);
  initState();
  buildRoad();
}

function draw() {
  const dt = DT * simSpeed;
  spawnerTick(dt);
  signalTick(dt);
  physicsTick(dt);
  simTime += dt;

  background('#2d2d44');
  image(roadBuf, 0, 0);    // static road (pre-rendered)
  drawLights();
  drawCars();
  drawHUD();
}

// ── UI callbacks (called from index.html) ──────────────────────────────────────
function toggleMode() {
  sig.adaptive = !sig.adaptive;
  const btn = document.getElementById('btn-mode');
  btn.textContent  = sig.adaptive ? 'Adaptive ON' : 'Fixed Cycle';
  btn.style.background = sig.adaptive ? '#27ae60' : '#c0392b';
}

function setScenario(la, lb, lc) {
  lanes.A.lam = la; lanes.B.lam = lb; lanes.C.lam = lc;
  const set = (id, val) => {
    document.getElementById('sl-'+id).value = val;
    document.getElementById('v-'+id).textContent = val;
  };
  set('lA', la); set('lB', lb); set('lC', lc);
}
