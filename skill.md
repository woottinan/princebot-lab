# PrincebotBlockCodeSimulator — Technical Reference

> Single-file HTML simulator (`PrincebotBlockCodeSimulator.html`)  
> Block Code editor + 3D physics + Firebase Realtime multiplayer  
> เวอร์ชัน: ~9000 lines, ไม่มี build step — แก้ไฟล์เดียว deploy ได้เลย

---

## 1. ไฟล์และ Dependencies

| ไฟล์ | หน้าที่ |
|---|---|
| `PrincebotBlockCodeSimulator.html` | ตัวหลัก — ทุกอย่างอยู่ในนี้ |
| `sumo_robot_model.js` | GLB model หุ่นยนต์ sumo (ต้องอยู่ root เดียวกัน) |
| `rollback/PrincebotBlockCodeSimulator.html` | backup ต้นฉบับ |

**CDN Libraries:**
- Three.js r128
- GLTFLoader (three@0.128.0)
- Blockly v9.3.3
- Firebase App + Database (compat SDK)
- Nunito font (Google Fonts)

---

## 2. ค่าคงที่หลัก

```javascript
CVW, CVH          // Canvas width/height (ปรับตาม arena, default 420×420)
GROUND_SCALE = 3  // canvas pixels → Three.js world units
ROBOT_W = 68      // ความกว้างหุ่น (px)
ROBOT_H = 86      // ความยาวหุ่น (px)
WHEEL_BASE = 54   // ระยะห่างล้อซ้าย-ขวา (px)
MAX_SPD = 180     // ความเร็วมอเตอร์สูงสุด (px/s)
ENC_PPX = 8       // Encoder pulses per pixel
_SUMO_R = 22      // รัศมี collision ของหุ่นใน sumo (px)
```

---

## 3. State หลัก

### `sim` — หุ่นผู้ใช้
```javascript
sim = {
  x, y,           // ตำแหน่งบน canvas (px)
  theta,          // ทิศทาง (radians)
  vx, vy,         // ความเร็ว (px/s)
  omegaActual,    // ความเร็วเชิงมุมจริง (rad/s, หลัง inertia)
  motors[6],      // ค่า motor 0-100 (index 1=ซ้าย, 2=ขวา)
  servos[6],      // มุม servo 0-180
  encoders[2],    // pulses สะสม
  pitch, roll, yaw, conYaw,  // IMU
  running,        // กำลัง simulate อยู่ไหม
  startTime,      // เวลาเริ่ม (ms)
  usDist, usDistL, usDistR, usDistFL, usDistFR,  // Ultrasonic (cm)
  s1..s5,         // Line/color sensors
}
```

### `sim2` — หุ่น opponent (solo AI หรือ PvP ghost)
```javascript
sim2 = { x, y, theta, vx, vy }
```

### Variables สำคัญอื่นๆ
```javascript
_curMotorL, _curMotorR  // ค่ามอเตอร์ after inertia filter
_prevSimX, _prevSimY    // ตำแหน่ง frame ก่อนหน้า (collision detection)
_lp                     // timestamp frame ล่าสุด (deltaTime)
_runGen                 // เพิ่มทุก runSim() — ตรวจ stale async code
_abortGen               // เพิ่มทุก stopSim() — abort delay() chains
```

---

## 4. Arena Modes

| Arena | Canvas | Entry Function | Physics |
|---|---|---|---|
| `grid` | 920×450 | `btnGrid` | Boundary clamp 12px |
| `sisaket` | 600×451 | `btnSisaket` | Boundary clamp |
| `sumo` | 420×420 | `btnSumo` | Circular ring + collision |
| `linefollow` | 356×633 | `btnLineFollow` | Boundary clamp |
| `middle` | 240×480 | `btnMiddle` | Boundary clamp |
| `high` | 240×480 | `btnHigh` | Boundary clamp |
| `quickboxdrop` | 240×240 | `btnQuickBoxDrop` | Boundary clamp |
| `apt` | 480×240 | `btnApt` | Boundary clamp, can pickup/dropoff |

**ตัวแปร arena:**
```javascript
window._arena     // string ชื่อ arena ปัจจุบัน
window._CVW       // canvas width ปัจจุบัน
window._CVH       // canvas height ปัจจุบัน
```

---

## 5. Physics Engine

### Motor Model
```javascript
// Dead zone
const mL = Math.abs(sim.motors[1]) < 5 ? 0 : sim.motors[1];

// Motor inertia (τ ≈ 70ms)
const k = Math.min(1, dt / 0.07);
_curMotorL += (mL - _curMotorL) * k;

// Motor noise (จำลอง PWM ripple)
const n = (Math.random()-0.5) * 0.6 * (moving/100) * (sumo ? 0.15 : 1);
_curMotorL += n; _curMotorR -= n;

// Motor asymmetry
const vL = (_curMotorL * 0.97 / 100) * MAX_SPD;
const vR = (_curMotorR * 1.00 / 100) * MAX_SPD;
```

### Kinematics (Differential Drive)
```javascript
const v = (vL + vR) / 2;
const omegaTarget = (vL - vR) / WHEEL_BASE;

// Rotational inertia (τ ≈ 80ms)
sim.omegaActual += (omegaTarget - sim.omegaActual) * Math.min(1, dt / 0.08);

sim.x += v * Math.cos(sim.theta) * dt;
sim.y += v * Math.sin(sim.theta) * dt;
sim.theta += sim.omegaActual * dt;
```

### Encoder
```javascript
sim.encoders[0] += vL * dt * ENC_PPX;
sim.encoders[1] += vR * dt * ENC_PPX;
```

### IMU
```javascript
sim.conYaw += sim.omegaActual * (180/Math.PI) * dt;
sim.yaw = (((sim.theta * 180/Math.PI) + 90) % 360 + 360) % 360;
sim.pitch = sim.roll = 0;  // 2D sim ไม่มี pitch/roll จริง
```

---

## 6. Sumo Physics

### `_sumoPhysics(dt, userVx, userVy)`
```javascript
const cx = CVW/2, cy = CVH/2;
const ringBound = CVW/2 - 5;  // ขอบในแถบขาว (px)

// Bot AI turn rate
const _spd   = {easy:30, medium:55, hard:85}[_sumoDiff] || 55;
const _turnRate = {easy:0.7, medium:1.2, hard:Infinity}[_sumoDiff] || 1.2;
// hard = instant snap; easy/medium = rotate at limited rad/s

// Robot-robot collision (elastic)
if (d < _SUMO_R*2) {
  const overlap = minD - d, nx = dx/d, ny = dy/d;
  if (_isSumoMulti) {
    // PvP: snap local + write force to Firebase
    sim.x -= nx*overlap;
    _sumoForceOut = {nx, ny, f: overlap};
  } else {
    // Solo: symmetric repulsion + impulse
    sim.x -= nx*overlap*0.5; sim2.x += nx*overlap*0.5;
    const relVn = (userVx-sim2.vx)*nx + (userVy-sim2.vy)*ny;
    if (relVn > 0) { /* apply momentum */ }
  }
}

// Fall detection
if (d1 > ringBound) _sumoFall('user');
if (d2 > ringBound) _sumoFall('opp');
```

### `_sumoFall(who)`
```javascript
// who = 'user' | 'opp'
window._sumoOver = true;
window._sumoFallAnim = {
  who,       // 'user'|'opp'|'ref' (referee perspective)
  grp,       // Three.js group ที่จะทำ animation
  sx, sy, sz,  // ตำแหน่งเริ่มต้น
  wx, wz,    // ทิศทางตก (normalized, ชี้ออกจากวง)
  startTime: performance.now(),
  done: false
};
// ถ้า PvP: P1 เขียน Firebase sumoResult + status:'waiting'
if (_isSumoMulti && who==='user') {
  db.ref('rooms/'+myRoom).update({
    sumoResult: {winner: _oppRoleFor(myRole), ts: Date.now()},
    status: 'waiting'
  });
}
```

### Fall Animation (ใน `drawScene()`)
```javascript
// รัน 700ms
const p = Math.min((now - _sfa.startTime) / 700, 1);
const ep = p*p;
_sfa.grp.position.x = _sfa.sx + _sfa.wx * ep * 180 * GROUND_SCALE;
_sfa.grp.position.z = _sfa.sz + _sfa.wz * ep * 180 * GROUND_SCALE;
_sfa.grp.position.y = _sfa.sy - ep*ep * 280;
_sfa.grp.rotation.x = _sfa.wz * ep * Math.PI * 0.5;
_sfa.grp.rotation.z = -_sfa.wx * ep * Math.PI * 0.5;
if (p >= 1) _sfa.done = true;
```

### Guard ใน `resetState()` (line 3616)
```javascript
// ไม่ clear animation ถ้ากำลังเล่นอยู่
if (!window._sumoFallAnim || window._sumoFallAnim.done)
  window._sumoFallAnim = null;
```

### READY/FIGHT Overlay
```javascript
// Trigger: status listener เห็น 'racing' ครั้งแรก
window._sumoCountdown = true;  // blocks physics()
el('sumoReadyText').textContent = 'READY';
setTimeout(() => {
  window._sumoCountdown = false;
  el('sumoReadyText').textContent = 'FIGHT!';
  setTimeout(() => { el('sumoReadyOverlay').style.display='none'; }, 1000);
}, 1000);
```

### Score System
```javascript
sumoScore = { p1: <wins>, p2: <wins> }  // Firebase
// ชนะครบ 2 → match winner → referee เห็นปุ่ม RESET แทน START
// P1 เท่านั้นที่ increment score (transaction):
db.ref('rooms/'+id+'/sumoScore/'+r.winner)
  .transaction(v => (v||0)+1);
```

---

## 7. Sensors

### Ultrasonic (Sumo เท่านั้น)
```javascript
// 5 ทิศทาง (องศาจาก forward)
sim.usDistFL  // -90° (front-left)
sim.usDistL   // -30°
sim.usDist    //   0° (center)
sim.usDistR   // +30°
sim.usDistFR  // +90° (front-right)
// ค่า 1-400 cm, 400 = out of range
// ปิดอัตโนมัติเมื่อ _joinAs() (Battle Room)
```

### Line/Color Sensors
```javascript
sim.s1..sim.s5  // 0-1023 (0=มืด, 1023=สว่าง)
// ADC_F(ch), ADC_B(ch) — อ่านจาก lens camera ใต้หุ่น
```

### TCS Color Sensor (High Arena)
```javascript
Read_Color_TCS(ch)  // ch 0-4
// คืนค่า [R, G, B, Brightness, Saturation]
```

---

## 8. 3D Scene (Three.js)

### Objects หลัก
```javascript
scene          // THREE.Scene
renderer       // WebGL, canvas#view
cam            // PerspectiveCamera(55°)
CAM_TARGET     // focus point

// Lighting
sun            // DirectionalLight(0xffffff, 0.85)
fill           // DirectionalLight(0xffffff, 0.25)

// Track
ground         // CircleGeometry (sumo) หรือ BoxGeometry (อื่น)
trackTex       // CanvasTexture จาก trkC canvas
```

### Robot meshes
```javascript
robotGroup     // user robot (box chassis + wheels + sensors + claw)
  r_chassis    // Black box 88×14×60
  r_fLens[8]   // Front lens cameras (sensor simulation)
  r_bLens[8]   // Back lens cameras
  r_wL, r_wR   // ล้อหน้า
  r_wBL, r_wBR // ล้อหลัง (4WD)
  clawGroup, claw2Group  // แขนคีบ
  r_servo5G    // arm actuator (QuickBoxDrop)

_userSumoGlb   // GLB model หุ่น sumo ของ user (แทน robotGroup ใน sumo)
_oppGroup      // GLB/group หุ่น opponent
_ghostGroups   // {p1: Group, p2: Group} clone สำหรับ multiplayer
  // tint: p1=0xdd2222, p2=0x2266ee, opacity=0.88
```

### Coordinate System
```javascript
// canvas 2D → Three.js 3D
x3d = (canvas_x - CVW/2) * GROUND_SCALE
z3d = (canvas_y - CVH/2) * GROUND_SCALE  // z = depth
y3d = height (0 = พื้น)
```

### Sumo Ring
```javascript
_sumoRingMesh  // CylinderGeometry (white wall)
// radius = (CVW/2) * GROUND_SCALE
// height = 20 units, y = -10
```

---

## 9. Battle Room — Firebase Structure

### `rooms/{roomId}/`
```javascript
{
  status: 'waiting' | 'racing' | 'paused',
  arena: 'sumo' | 'grid' | 'linefollow' | 'middle' | 'high' | 'quickboxdrop',
  referee: <uid>,
  timerStart: ServerTimestamp,
  timeLimit: <seconds>,   // 0 = ไม่จำกัด
  lastSeen: ServerTimestamp,  // referee heartbeat ทุก 60s

  // P1/P2 arenas:
  p1: { uid, running, finalTime, finalScore },
  p2: { uid, running, finalTime, finalScore },

  // Multi-player arenas (QBD/RT/Middle/High):
  players: {
    <uid>: { name, running, score, bestLap, lapCount, time }
  },

  // Middle/High:
  midLayout: string[32], midRotations: number[32],
  highLayout: string[32], highRotations: number[32],

  // QBD Lottery:
  qbdDraw: { step, start, chk1, chk2, box1..box4, finish },

  // Sumo:
  sumoScore: { p1: <wins>, p2: <wins> },
  sumoResult: { winner: 'p1'|'p2', ts: <ms> },

  // Apt (Delivery Robot):
  aptLayout: string[32],      // tile names, column-major index (xi*4+yi)
  aptRotations: number[32],   // rotation per tile (0-3, each = ×90°)
  players: {
    <uid>: { name, running, score, bestScore, time }
  },

  // Pause:
  pausedAt: <ms> | null
}
```

### `rooms/{roomId}/{role}/pos`
```javascript
{
  x, y,       // canvas pixels
  t,          // theta (radians)
  cw, ch,     // canvas size (sender)
  s1, s2, s5, // servo angles
  v5,         // servo5
  // Sumo push force:
  sff,        // force magnitude
  sfx, sfy,   // force direction
}
```

---

## 10. Battle Room — Functions

### `raceCreate()` — referee สร้างห้อง
```javascript
// สร้าง ID 6 ตัวอักษร (A-Z, 2-9, ไม่มี O/0/I/1)
// เขียน Firebase rooms/{id} พร้อม lastSeen
// เรียก _joinAs(id, 'referee')
```

### `raceJoin(id)` — เข้าร่วมห้อง
```javascript
// ตรวจ referee.uid === myUid → rejoin referee
// ตรวจ p1.uid === myUid → rejoin p1
// ถ้า p1.uid null → join p1
// ถ้า p2.uid null → join p2
```

### `_joinAs(id, role)` — setup หลัง join
```javascript
myRoom = id; myRole = role;
// ตั้งตำแหน่งเริ่มตาม arena + role
// ปิด Ultrasonic, ซ่อน sumoDiffHud
// ตั้ง Firebase listeners:
//   rooms/{id} → _updateUI (room-level)
//   rooms/{id}/p1/pos, p2/pos → ghostPos + _drBuf
//   rooms/{id}/sumoResult → fall anim trigger
//   rooms/{id}/status → READY/FIGHT overlay
//   rooms/{id}/sumoScore → match winner display
// ตั้ง heartbeat (referee, ทุก 60s)
// ตั้ง posInterval (p1/p2, ทุก 33ms)
```

### `raceStart()` — referee กด START
```javascript
// ตรวจ sumoScore >= 2 → reset score (new match)
// ตรวจ !hasPrevRound → reset score (fresh start)
// update: { status:'racing', timerStart, sumoResult:null, [sumoScore] }
```

### `raceLeave()` — ออกจากห้อง
```javascript
// off() Firebase listeners
// clearInterval heartbeat + posInterval
// ถ้า referee → db.remove(rooms/{id}) ทันที
// ล้าง myRoom, myRole, ghostPos, _drBuf, _ghostGroups
```

### `_cleanStaleRooms()` — auto cleanup (รันตอน init)
```javascript
const TTL = 10 * 60 * 1000;  // 10 นาที
// ลบห้องที่: !lastSeen หรือ (now - lastSeen) > TTL
```

---

## 11. Referee Ghost Rendering

### Flow
```
Firebase listener → ghostPos[k] + _drBuf[k].push({x,y,t,ts})
mainLoop → drawScene → _raceUpdateGhosts()
```

### `_drBuf` — Interpolation Buffer
```javascript
window._drBuf = {
  p1: [{x, y, t, ts: performance.now()}, ...],  // max 6 entries
  p2: [...]
}
// เก็บ pos packets พร้อม local timestamp
// Clear เมื่อ: raceLeave, _updateUI waiting reset
```

### `_applyInterp(key, mesh, rotDirect)` — referee sumo render
```javascript
const RDELAY = 80;  // ms ย้อนหลัง
const rt = now - RDELAY;

if (buf.length===1 || buf[0].ts >= rt) {
  // packet เดียว หรือ render time ก่อน buffer → ใช้ packet แรก
} else if (buf[last].ts <= rt) {
  // render time เลย buffer → dead-reckon จาก 2 packet สุดท้าย
  // velocity cap = 200 units/s, extrapolate max 150ms
} else {
  // ปกติ → linear interpolate ระหว่าง 2 packet ที่คร่อม rt
  alpha = (rt - p0.ts) / (p1.ts - p0.ts);
  px = p0.x + (p1.x - p0.x) * alpha;
}

// Guard: ถ้า _sumoFallAnim กำลังเล่นกับ mesh นี้ → skip overwrite
if (_sfa && !_sfa.done && _sfa.grp === mesh) return;

mesh.position.x = px;
mesh.position.z = pz;
```

### Ghost ใน Non-Sumo Arenas
```javascript
// ใช้ _ghostGroups (clone tinted) + lerp α=0.35 ต่อ frame
g.position.x += (target.px - g.position.x) * 0.35;
g.quaternion.slerp(targetQ, 0.35);
```

---

## 12. Block Code Editor

**Blockly v9.3.3** — categories และ blocks หลัก:

| Category | Blocks สำคัญ |
|---|---|
| Motion | `fd`, `bk`, `tl`, `tr` (speed) |
| Motor | `motor(ch, speed)`, `motorStop`, `ao()` |
| Servo | `servoRun(ch, angle)`, `servoSweep` |
| Sensor | `ADC(ch)`, `ultrasonic`, `Read_status_sensor` |
| PID | `Run_PID(speed,kp,kd)`, `Run_PID_until_*` |
| IMU | `getYaw()`, `getPitch()`, `getRoll()`, `turnByAngle(angle,cond)` |
| Encoder | `get_pulse_Encoder(ch)`, `resetEncoder(ch)` |
| Color | `Read_Color_TCS(ch)` |
| Display | `printText`, `drawString`, `fillScreen` |
| Audio | `buzzer(freq,ms)`, `softTone` |
| Flow | `delay(ms)`, `wait_SW1()`, `__yield__()` |

---

## 13. UI Elements หลัก

### Panels
| ID | หน้าที่ |
|---|---|
| `racePanel` | Battle Room panel ทั้งหมด |
| `raceLobby` | Create/Join room |
| `raceRoom` | In-room UI |
| `tftPanel` | TFT display จำลอง |
| `sensorPanel` | Sensor visualization |
| `consoleWin` | Serial log |
| `compileLog` | Block compile output |
| `blocklyArea` | Blockly workspace |

### Battle Room
| ID | หน้าที่ |
|---|---|
| `raceRoomId` | แสดง Room ID (click to copy) |
| `raceTimer` | Timer MM:SS:MS |
| `raceStartBtn` | Referee START / RESET |
| `raceRunBtn` | Player RUN |
| `raceStopBtn` | Player FINISH |
| `raceLeaveConfirmBox` | Confirm leave dialog |
| `raceP1Status` | P1 status + stars |
| `raceP2Status` | P2 status + stars |
| `raceRole` | แสดง role ปัจจุบัน |

### Sumo Overlays
| ID | หน้าที่ |
|---|---|
| `sumoResultOverlay` | WIN!/LOSE!/MATCH WIN! |
| `sumoResultText` | ข้อความผลลัพธ์ |
| `sumoResultScore` | แสดงคะแนน "1 — 0" |
| `sumoReadyOverlay` | READY/FIGHT! countdown |
| `sumoReadyText` | ข้อความ READY หรือ FIGHT! |
| `sumoDiffHud` | ปุ่ม EASY/MED/HARD (ซ่อนในห้องแข่ง) |

### Score HUDs (clickable toggle detail)
| ID | Arena |
|---|---|
| `qbdScoreHud` | QuickBoxDrop |
| `gridScoreHud` | Grid |
| `sisaketScoreHud` | Sisaket |
| `midScoreHud` | Middle |

---

## 14. Window Globals สำคัญ

### State flags
```javascript
window._arena           // arena ปัจจุบัน
window._CVW, _CVH       // canvas size
window._GROUND_SCALE    // 3D scale
window.myRole           // 'p1'|'p2'|'player'|'referee'
window.myRoom           // room ID
window._isSumoMulti     // sumo PvP mode
window._isQBDMulti      // QBD multi mode
window._isRTMulti       // Robotracer multi mode
window._isMidMulti      // Middle multi mode
window._isHighMulti     // High multi mode
```

### Sumo
```javascript
window._sumoOver        // round ended
window._sumoFallAnim    // { who, grp, sx,sy,sz, wx,wz, startTime, done }
window._sumoCountdown   // blocks physics() during READY
window._sumoReadyShown  // ป้องกัน READY ขึ้นซ้ำ
window._sumoMatchWinner // 'p1'|'p2'|null
window._sumoDiff        // 'easy'|'medium'|'hard'
window._sumoForceOut    // { nx, ny, f } ส่ง push force ไป Firebase
window._sumoForceIn     // { nx, ny, f, ts } รับ push force จาก Firebase
window._userSumoGlb     // GLB model ของ user
window._oppGroup        // opponent group
window._drBuf           // interpolation buffer {p1:[...], p2:[...]}
window.ghostPos         // {p1:{x,y,t,...}, p2:{...}} ล่าสุด
```

### Layout (Middle/High)
```javascript
window._middleLayout        // string[32]
window._middleRotations     // number[32]
window._highLayout          // string[32]
window._highRotations       // number[32]
window._midEditMode         // edit mode toggle
window._highEditMode
window._midNeedsBaseRedraw  // redraw flag
```

### Apt (Delivery Robot)
```javascript
window._isAptMulti          // apt multi-player mode active
window._aptLayout           // string[32] — tile layout (column-major xi*4+yi)
window._aptRotations        // number[32] — tile rotations
window._aptTileImages       // { [tileName]: HTMLImageElement } — decoded base64 tile PNGs
window._aptImgCache         // {} — cleared on layout change to force image reload
window._aptCanMeshes        // Three.js Group[4] for the 4 cans
window._aptCanOrigins       // {x, z}[4] — initial world positions of cans
window._aptScoredSet        // Set<number> — can indices already delivered to dest
window._aptScore            // current score (0-4)
window._aptBestScore        // best score this race
window._aptScoreLocked      // true once race ends (stop scoring)
window._aptRaceStart        // performance.now() at race start (set by status→'racing')
window._lastAptLayKey       // layout.join('|') — change detection key
window._aptNeedsBaseRedraw  // redraw flag
window._aptSnapPts          // [{x,y,theta}] — claw snap grid points
```

### Callbacks
```javascript
window._raceUpdateGhosts()      // เรียกจาก drawScene ทุก frame
window._setSumoDiff(level)      // เปลี่ยน bot difficulty
window._sumoRematch()           // rematch button handler
window._showRaceWinner()        // winner announcement
window._gridGetScore()          // getter คะแนน
window._sisaketGetScore()
window._middleGetScore()
window._highGetScore()
window._rtFmtMs(ms)             // format milliseconds
```

---

## 15. Utility Functions

```javascript
el(id)                  // document.getElementById shorthand
fmt(ms)                 // ms → "MM:SS" หรือ "HH:MM:SS"
genId()                 // 6-char room ID (A-Z, 2-9, ไม่มี O/0/I/1)
_oppRoleFor(r)          // 'p1'↔'p2'
cacheTrack()            // regenerate ground texture
resetState()            // reset sim, motors, servos (มี guard สำหรับ _sumoFallAnim)
stopSim()               // หยุด sim + abort generator
runSim()                // เริ่ม simulate จาก block code
drawScene()             // render 3D frame (รัน 60fps via requestAnimationFrame)
mainLoop(now)           // game loop: physics → drawScene → rAF
_cleanStaleRooms()      // ลบห้อง Firebase ที่ไม่มี lastSeen หรือเก่า > 10 นาที
```

---

## 16. Firebase Config
```javascript
{
  apiKey:            "AIzaSyCfy1TSWgEbIcL8yR69xwoTGEDaXlrd25s",
  authDomain:        "princebot-pvp.firebaseapp.com",
  databaseURL:       "https://princebot-pvp-default-rtdb.asia-southeast1.firebasedatabase.app",
  projectId:         "princebot-pvp",
  storageBucket:     "princebot-pvp.firebasestorage.app",
  messagingSenderId: "16107251149"
}
```

---

## 17. Known Behaviors / Edge Cases

| กรณี | พฤติกรรม |
|---|---|
| Firebase reconnect (~30-60s) | กรรมการอาจเห็นหุ่น dead-reckon ชั่วคราว แล้วกลับมา smooth |
| referee ปิด browser โดยไม่ออก | ห้องค้างจนกว่าจะมีคนเปิดเว็บและ _cleanStaleRooms() ทำงาน |
| sumoResult + status:'waiting' fire พร้อมกัน | ลำดับ listener ไม่ deterministic แต่ 800ms timeout cover ทั้งคู่ |
| ผู้เล่นตกขอบก่อน FIGHT! | ป้องกันด้วย _sumoCountdown → physics() return early |
| ห้องเก่าไม่มี lastSeen | _cleanStaleRooms() ลบทันที (condition !r.lastSeen) |
| apt: score reset เมื่อวางกระป๋อง | เกิดเมื่อ `_updateUI` เรียก `drawAptArena()` → `showAptCans()` ทุก Firebase update แก้ด้วย `if(_aptChanged)` guard |

---

## 18. Apt Arena (Delivery Robot) — ละเอียด

### Layout
- Canvas **480×240** — grid **8 คอลัมน์ × 4 แถว** (xi=0..7, yi=0..3)
- Index เก็บแบบ **column-major**: `idx = xi*4 + yi`
- tile PNG 60×60px ถูก embed เป็น base64 ใน `window._aptTileImages`

### Tile Images
```javascript
// ชื่อ tile ตัวอย่าง
'R4_C4'    // START tile
'D_Zone'   // Destination zone (วางกระป๋อง)
'empty'    // ช่องว่าง
// ... ฯลฯ (~32 ชนิด)
// โหลดเสร็จทั้งหมด → onAllLoaded() → drawAptArena() แสดงผล
```

### Can Mechanics
```javascript
// 4 กระป๋อง (_aptCanMeshes[0..3])
// วาง: ตำแหน่ง origin ใน _aptCanOrigins[i]
// หุ่นเดินผ่านกระป๋อง → claw pickup → servo วาง → dropoff ที่ D_Zone
// showAptCans()  → reset กระป๋องทั้งหมดกลับ origin (เรียกเฉพาะ layout เปลี่ยน)
// hideCans()     → ซ่อน all cans (เรียกก่อน showAptCans)
```

### Scoring System
```javascript
// _checkAptDestScore()
//   วนดู _aptCanMeshes ทุกตัว
//   ถ้า mesh อยู่บน D_Zone tile → เพิ่ม _aptScoredSet
//   _aptScore = _aptScoredSet.size
//   ถ้า _aptScore > _aptBestScore → update _aptBestScore

// _aptBroadcastScore(score, time)
//   เขียน Firebase: players/{uid}/score = score, time = time

// _resetAptScore()
//   _aptScore = 0, _aptBestScore = 0
//   _aptScoredSet.clear()
//   _aptScoreLocked = false
```

### Race Flow (apt multi)
```
referee กด START
  → Firebase status = 'racing'
  → _updateUI (ผู้เล่น): status==='racing' → _raceAutoStarted check
  → stopSim() + resetPosition() + resetState()
  → window._aptRaceStart = performance.now()

referee กด 🎲 Random (shuffle)
  → Firebase aptLayout/aptRotations update
  → _updateUI (ผู้เล่น): _aptChanged=true
  → drawAptArena() + resetPosition() + _resetAptScore()

ผู้เล่นวางกระป๋องที่ D_Zone
  → _checkAptDestScore() → _aptBroadcastScore()
  → Firebase players/{uid}/score update (ไม่ได้ redraw arena)
  → _updateUI fire อีกครั้ง แต่ _aptChanged=false → skip drawAptArena()
  → SCORE ไม่รีเซ็ต ✓
```

### `resetPosition()` สำหรับ apt (line ~3897)
```javascript
// ค้นหา 'R4_C4' ใน _aptLayout
// idx = _lay.indexOf('R4_C4')
// sim.x = Math.floor(idx/4)*60 + 30   // xi * tileW + half
// sim.y = (idx%4)*60 + 30              // yi * tileH + half
// sim.theta = Math.PI                  // หน้าไปทางซ้าย
// fallback: sim.x=210, sim.y=210
```

---

## 19. PowerShell Encoding Warning (สำคัญมาก)

### ปัญหา
ไฟล์ `PrincebotBlockCodeSimulator.html` เป็น **UTF-8** แต่ Windows Thai locale default ANSI = **CP874**

`Get-Content` โดยไม่ระบุ `-Encoding UTF8` จะอ่านเป็น CP874 → เขียนกลับด้วย `WriteAllText(UTF8)` → **Thai text เพี้ยน (corrupt)**

แต่ละ pass ขยายไบต์ Thai ~3x เช่น emoji 🗺 (4 bytes) → หลัง 2 pass → 30 bytes

### กฎ: อ่าน/เขียนไฟล์นี้ใน PowerShell

```powershell
# ✅ ถูก — อ่าน UTF-8 ถูกต้อง
$text = [System.IO.File]::ReadAllText($path, [System.Text.Encoding]::UTF8)
# ... แก้ไข ...
[System.IO.File]::WriteAllText($path, $fixed, [System.Text.Encoding]::UTF8)
# ⚠️ อ่านและเขียนต้องอยู่ใน PowerShell call เดียวกัน — ตัวแปรไม่ persist ข้าม calls

# ❌ ผิด — Get-Content ใช้ CP874 บน Thai Windows
$text = Get-Content $path -Raw
```

### Prevention Checklist (ทำทุกครั้งก่อนแก้ไฟล์ด้วย PowerShell)

| # | ทำอะไร | ทำไม |
|---|---|---|
| 1 | ใช้ `[System.IO.File]::ReadAllText($path, [System.Text.Encoding]::UTF8)` เสมอ | `Get-Content` ใช้ CP874 บน Thai Windows → corrupt |
| 2 | อ่าน + แก้ + เขียน ใน **PowerShell call เดียวกัน** | ตัวแปรไม่ persist ข้าม calls → `$fixed` = null → เขียนไฟล์ว่าง |
| 3 | ตรวจขนาดไฟล์หลังเขียน: ต้องใกล้เคียงต้นฉบับ | ถ้าน้อยกว่ามาก = เขียน null ไป |
| 4 | Backup ก่อนแก้ขนาดใหญ่: `Copy-Item $path "$path.bak"` | ถ้าเกิด corrupt จะ repair ได้ |
| 5 | ไม่ใช้ `Edit` tool สำหรับ block ยาว (>50 บรรทัด) ใน UTF-8 ไฟล์ใหญ่ | ใช้ PowerShell `Replace` แทน — แม่นยำกว่า |
| 6 | หลังเขียนเสร็จ verify ด้วย: `$text.Contains('กรรมการ')` + `$text.Contains('🏁')` | ตรวจว่า Thai + emoji ยังอยู่ครบ |

### ตรวจสอบก่อนเสมอ (Quick Health Check)
```powershell
$path = 'E:\princebot-lab\PrincebotBlockCodeSimulator.html'
$t = [System.IO.File]::ReadAllText($path, [System.Text.Encoding]::UTF8)
Write-Host "Size: $([System.IO.File]::ReadAllBytes($path).Length) bytes"
Write-Host "Thai OK: $($t.Contains('กรรมการ'))"
Write-Host "Emoji OK: $($t.Contains('🏁'))"
Write-Host "Corrupt pattern: $(([regex]::Matches($t,'เน€เธ')).Count)"
```

### Repair (ถ้า corrupt ไปแล้ว N pass)
```powershell
# Repair 1 pass:
function Repair($t) {
  $cp874 = [System.Text.Encoding]::GetEncoding(874)
  $utf8  = [System.Text.Encoding]::UTF8
  return $utf8.GetString($cp874.GetBytes($t))
}
# Repair N pass → เรียก N ครั้ง (ต้องรู้จำนวน pass ที่ corrupt ไป)
# วิธีตรวจจำนวน pass: หา emoji ที่รู้ bytes ต้นฉบับ แล้วนับ bytes ที่ expand
# 🏁 ต้นฉบับ = F0 9F 8F 81 (4 bytes)
# หลัง 1 pass = 12 bytes, หลัง 2 pass = 36 bytes ฯลฯ
```
