/* ============================== SnoBots: two LIMOs in one world (namespaces, TF prefixes, remapping) ============================== */
// Each robot is a whole LIMO (the same drivers, motion modes, lidar, camera, navigation) whose nodes live in its own namespace
// (/robot1, /robot2) and whose frames carry its name (robot1/base_link). Both share one ROS graph, one physics world and the
// city arena. The terminal runs on a laptop on the robots' network: it sees every topic, and `ssh robot1` opens a shell on a
// robot, where that robot's driver packages are installed. Each robot runs amcl, which hangs its odom frame below the shared
// 'map', so TF can relate one robot to the other through the map.
const FLEET_ROBOTS = [
  { name: 'robot1', start: [2.6, 0.625, 0], body: 'navy', stripe: 'blue', ui: '#2F6FD0', ray: 0x3D8BFF, goalM: 'blue', badge: '#2F6FD0' },
  { name: 'robot2', start: [1.0, 0.625, 0], body: 'shell', stripe: 'accent', ui: '#E8590C', ray: 0xFF7A1A, goalM: 'orange', badge: '#E8590C' },
];
const FLEET_ARENA = Object.assign({}, LIMO_ARENA, { start: FLEET_ROBOTS[0].start });
// what each machine has installed: the robots carry their drivers, the laptop only the tools
const FLEET_TOOLS = { tf2_ros: ['tf2_echo', 'static_transform_publisher'], teleop_twist_keyboard: ['teleop_twist_keyboard'], topic_tools: ['relay'], limo_bringup: ['navigation.launch.py', 'lane_follow.launch.py'] };
const FLEET_ROBOT_PKGS = { robot_state_publisher: ['robot_state_publisher'], limo_base: ['limo_base_node'], ydlidar_ros2_driver: ['ydlidar_ros2_driver_node'], orbbec_camera: ['orbbec_camera_node'], nav2_amcl: ['amcl'], limo_bringup: ['limo_start.launch.py', 'navigation.launch.py', 'lane_follow.launch.py'] };
const FLEET_BRINGUP = ['rsp', 'laser_tf', 'base', 'lidar', 'camera', 'amcl'];

/* ---------- one robot of the fleet: a LIMO in a namespace ---------- */
class FleetLimo extends LimoSim {
  constructor(fleet, R) {
    const fd = fleet.def;
    super(Object.assign({}, fd, { id: R.name, name: R.name, ns: '/' + R.name, fp: R.name + '/', fleet, bus: fleet.bus, world: fleet.world, start: R.start, odomAtSpawn: true, arena: fleet.A, desc: () => limoDesc({ body: R.body, stripe: R.stripe }), missions: [], pkgs: {}, cobot: false, mSlam: null }));
    this.R = R; this.host = R.name;
    // two chassis meeting face to face push apart along that face (see PhysWorld.boxBoxSat)
    this.rb.geoms.forEach(g => { if (g.tag === 'chassis') g.sat = true; });
  }
  // one log for the whole fleet (the Fix it tab shows both robots' launch output)
  get logs() { return this.fleet ? this.fleet.logs : this._logs; }
  set logs(v) { if (this.fleet) this.fleet.logs = v; else this._logs = v; }
  get onLog() { return this.fleet ? this.fleet.onLog : null; }
  set onLog(v) { /* the fleet's */ }
  // the launch system's own lines say which robot they came from
  logTag(line, raw) { return raw ? `[${this.host}] ${line}` : line; }
  reset() { super.reset(); this.light = this.fleet.light; this.amclT = null; this.amclAt = null; this.scanFrame = null; }
  // the fleet runs the traffic light and the missions
  lightStep() { }
  missionTick() { }
  complete() { }
  event(type, data) { this.fleet.unitEvent(this, type, data); }
  extraProcs() { return ['amcl']; }
  pkgs() { return Object.assign({}, FLEET_TOOLS, FLEET_ROBOT_PKGS); }
  behaviors() { const b = super.behaviors(); delete b['slam.launch.py']; return b; }
  procDefs() {
    if (this._pdf) return this._pdf;
    const B = this.bus, TF = 'tf2_msgs/msg/TFMessage';
    return (this._pdf = Object.assign({}, super.procDefs(), {
      // localization on the shared map: publishes map -> <odom_frame_id> once it can place the robot's scans
      amcl: { pkg: 'nav2_amcl', exe: 'amcl', node: '/amcl', kind: 'localization',
        params: () => [['global_frame_id', 'map', 'string', null, true], ['odom_frame_id', 'odom', 'string', null, true], ['base_frame_id', 'base_footprint', 'string', null, true], ['scan_topic', 'scan', 'string', null, true], ['tf_broadcast', true, 'bool'], ['update_min_d', 0.25, 'double', [0, 5]], ['update_min_a', 0.2, 'double', [0, 6.3]]],
        launch: (ns) => ({ odom_frame_id: SnoSim.pfx(ns) + 'odom', base_frame_id: SnoSim.pfx(ns) + 'base_footprint' }),
        start: (rec) => {
          const n = rec.node, [x, y, th] = this.def.start; this.amclT = null; this.amclAt = null; this.tn.amclPose = rec.R('amcl_pose');
          B.advertise(n, this.tn.amclPose, 'geometry_msgs/msg/PoseWithCovarianceStamped', { dur: 'TRANSIENT_LOCAL', depth: 1 }); B.advertise(n, '/tf', TF);
          rec.un.push(B.subscribe(n, rec.R(String(this.P(n, 'scan_topic') || 'scan')), 'sensor_msgs/msg/LaserScan', (m) => this.onAmclScan(m), { rel: 'BEST_EFFORT', depth: 5 }), B.subscribe(n, '/tf', TF, () => {}), B.subscribe(n, '/tf_static', TF, () => {}, { dur: 'TRANSIENT_LOCAL', depth: 1 }));
          this.log(n, 'INFO', 'Configuring'); this.log(n, 'INFO', `Received a ${Math.round(this.A.W / 0.05)} X ${Math.round(this.A.H / 0.05)} map @ 0.050 m/pix`);
          this.log(n, 'INFO', `Setting pose (${(this.t || 0).toFixed(6)}): ${x.toFixed(3)} ${y.toFixed(3)} ${th.toFixed(3)}`); this.log(n, 'INFO', 'Activating');
        },
        stop: () => { this.amclT = null; this.amclAt = null; this.tn.amclPose = null; } },
    }));
  }
  // amcl places each scan on the robot: it needs odom -> base from the base driver and base -> the scan's frame
  onAmclScan(m) {
    const n = this.pn('amcl'), fr = (m.header && m.header.frame_id) || '', od = String(this.P(n, 'odom_frame_id')), bs = String(this.P(n, 'base_frame_id'));
    const ok = !!this.procs.base && od === this.baseFrames().odom && !!this.lookup(od, bs) && !!this.lookup(bs, fr);
    if (ok) { this.amclT = this.t; return; }
    this.warnEvery('amcl_tf', 4, n, `Message Filter dropping message: frame '${fr}' at time ${(this.t || 0).toFixed(3)} for reason 'discarding message because the queue is full'`);
  }
  amclUp() { const r = this.procs.amcl; return !!r && this.P(r.node, 'tf_broadcast') !== false && this.amclT != null && this.t - this.amclT < 2.5; }
  // only amcl hangs a fleet robot's odom frame below 'map'
  locOdom() { return this.procs.amcl && this.amclUp() ? String(this.P(this.pn('amcl'), 'odom_frame_id')) : null; }
  locNode() { return this.procs.amcl && this.amclUp() ? this.pn('amcl') : null; }
  // amcl_pose comes with each filter update: after the robot moves update_min_d metres or turns update_min_a radians
  publishExtra() {
    if (!this.procs.amcl || !this.tn.amclPose || !this.amclUp()) return;
    const n = this.pn('amcl'), a = this.amclAt;
    if (a && Math.hypot(this.x - a[0], this.y - a[1]) < this.P(n, 'update_min_d') && Math.abs(wrapPi(this.th - a[2])) < this.P(n, 'update_min_a')) return;
    this.amclAt = [this.x, this.y, this.th]; const cov = new Array(36).fill(0); cov[0] = cov[7] = 0.0025; cov[35] = 0.0007;
    this.pub(n, this.tn.amclPose, 'geometry_msgs/msg/PoseWithCovarianceStamped', { header: { stamp: stampNow(), frame_id: 'map' }, pose: { pose: { position: { x: +this.x.toFixed(4), y: +this.y.toFixed(4), z: 0 }, orientation: { x: 0, y: 0, z: Math.sin(this.th / 2), w: Math.cos(this.th / 2) } }, covariance: cov } });
  }
  scan() { super.scan(); this.scanFrame = this.procs.lidar ? String(this.P(this.pn('lidar'), 'frame_id') || '') : null; }
  // a 2D lidar sees the other LIMO only where its scan plane cuts it: the other robot's lidar head
  extraScan(ox, oy, inc) {
    const a0 = this.th - Math.PI;
    for (const u of this.fleet.units) {
      if (u === this) continue; const L = u.kin.T.laser_link; if (!L) continue;
      const r = 0.036, dx = L[3] - ox, dy = L[7] - oy, d = Math.hypot(dx, dy); if (d <= r + 0.01) continue;
      const b = Math.atan2(dy, dx), hw = Math.asin(r / d);
      for (let i = 0; i < this.ranges.length; i++) {
        const da = wrapPi(a0 + i * inc - b); if (Math.abs(da) > hw) continue;
        const s = d * Math.sin(da), t = d * Math.cos(da) - Math.sqrt(Math.max(0, r * r - s * s));
        if (t < this.ranges[i]) this.ranges[i] = Math.max(0.1, t);
      }
    }
  }
  // the scan is drawn where TF puts its frame on the map, as RViz would (a wrong frame_id draws it in the wrong place)
  scanOrigin() { const M = this.scanFrame ? this.fleet.inMap(this.scanFrame) : null; return M ? [M[3], M[7], M[11], Math.atan2(M[4], M[0])] : null; }
}

/* ---------- the fleet: the arena, the graph and the two robots ---------- */
class FleetSim extends SnoSim {
  constructor(def) {
    super(def);
    this.A = def.arena; this.cw = new CarWorld(this.A); this.lane = this.A.road ? laneLoop(this.A.road, this.A.road.r + this.A.road.lane) : null;
    this.world = new PhysWorld({ h: 1 / 480, mu: 0.9 }); this.buildStatics();
    this.balls = (this.A.balls || []).map(b => { const sys = physSphere('ball_' + b.color, BALL_R, 0.12, { mu: 0.7 }); this.world.add(sys); return Object.assign({ sys }, b); });
    this.light = { t: 0, s: 'green' }; this.logs = []; this.ns = '';
    this.units = FLEET_ROBOTS.map(R => new FleetLimo(this, R)); this.sel = 0;
    this.bus.onClash = (p, s, t, pol) => this.onBusClash(p, s, t, pol);
    this.reset();
  }
  unit() { return this.units[this.sel] || this.units[0]; }
  unitOn(host) { return this.units.find(u => u.host === host) || null; }
  // a warning about a node goes to the robot that runs it (its terminal, if it was started by hand)
  logOwner(node) { return this.units.find(u => Object.values(u.procs).some(r => r.node === node)) || this; }
  reset() {
    (this.balls || []).forEach(b => { b.sys.setYaw(b.x, b.y, BALL_R, 0); b.sys.zeroVel(); });
    Object.assign(this.light, { t: 0, s: 'green' }); this.grab = null; this.grabU = null;
    this.units.forEach(u => u.reset()); this.world.cache.clear();
    this.st = { f2: 0, f2a: null, f4: 0, f8: 0, kb: new Set(), p: this.units.map(u => [u.x, u.y]), d: [0, 0] };
  }
  /* ---------- ROS ---------- */
  setupRos() {
    const B = this.bus;
    // the TF tree is what is published: every static transform on /tf_static, whoever sends it
    B.onPublish = (node, topic, type, msg) => { if (topic === '/tf_static' && msg && msg.transforms) this.noteStatic(node, msg.transforms); };
    B.onRemove = (node) => { this.tfStatic.delete(node); };
    B.topic('/tf_static', 'tf2_msgs/msg/TFMessage').latched = true;
    this.units.forEach(u => { u.started = true; u.setupRos(); });
  }
  // both robots boot with their bringup; a ticket's cfg is per robot: { robot2: { lidar: { params: { frame_id: … } } } }
  restoreRobot(cfg = {}) {
    this.units.forEach(u => u.restoreRobot(cfg[u.host] || {}));
    const B = this.bus; [...B.nodes.keys()].filter(n => /^\/(static_transform_publisher_|relay)/.test(n)).forEach(n => B.removeNode(n));
    B.clashes.clear();
    if (this.isCur()) SnoUI.refreshTab('control');
  }
  /* ---------- simulation step ---------- */
  step(dt) {
    this.t += dt; const U = this.units;
    U.forEach(u => { u.t = this.t; u.teleopTick(); u.behTick(dt); });
    const n = 4, h = dt / n; this.world.h = h / 2;
    for (let i = 0; i < n; i++) { U.forEach(u => { u.baseCtl(h); if (u.grab) u.grabCtl(); }); this.ballCtl(); if (this.grab) this.grabCtl(); this.world.step(); this.world.step(); }
    U.forEach(u => { u.readState(dt); u.publish(dt); u.camTick(); });
    const L = this.light; L.t += dt; const cyc = { green: [6, 'yellow'], yellow: [1.5, 'red'], red: [5, 'green'] }[L.s]; if (L.t >= cyc[0]) { L.t = 0; L.s = cyc[1]; }
    this.st.d = U.map((u, i) => { const p = this.st.p[i], d = Math.hypot(u.x - p[0], u.y - p[1]); this.st.p[i] = [u.x, u.y]; return d < 0.5 ? d : 0; });
    this.missionTick(dt);
    if (this.fix) SnoFix.tick(this, dt);
  }
  /* ---------- TF across robots: each robot's tree, joined through 'map' ---------- */
  // pose of a frame on the map (null when its tree does not reach the map)
  inMap(f, d = 0) {
    if (!f || d > 16) return null; if (f === 'map') return K3.I();
    for (const u of this.units) { const P = u.poseOf(f); if (!P) continue; const M = u.poseOf('map'); if (M) return K3.mul(K3.inv(M), P); }
    const st = this.staticOf(f); if (st) { const P = this.inMap(st.parent, d + 1); return P ? K3.mul(P, st.T) : null; }
    return null;
  }
  // a tree of static transforms only (a robot description published without its base driver, say)
  staticRoot(f) { let T = K3.I(); for (let d = 0; d < 16; d++) { const st = this.staticOf(f); if (!st) return { root: f, T }; T = K3.mul(st.T, T); f = st.parent; } return null; }
  lookup(a, b) {
    const A = this.inMap(a), Bm = this.inMap(b); if (A && Bm) return K3.mul(K3.inv(A), Bm);
    for (const u of this.units) { const X = u.poseOf(a), Y = u.poseOf(b); if (X && Y) return K3.mul(K3.inv(X), Y); }
    const ra = this.staticRoot(a), rb = this.staticRoot(b); return ra && rb && ra.root === rb.root ? K3.mul(K3.inv(ra.T), rb.T) : null;
  }
  // every frame someone publishes, connected or not (tf2_echo tells "does not exist" from "not part of the same tree")
  frames() {
    const out = new Set(); this.units.forEach(u => u.frames().forEach(f => out.add(f)));
    this.tfStatic.forEach(m => m.forEach((v, c) => { out.add(c); if (v.parent) out.add(v.parent); }));
    this.units.forEach(u => { if (u.procs.base) { const bf = u.baseFrames(); out.add(bf.odom); out.add(bf.base); } });
    if (!this.units.some(u => u.locOdom())) out.delete('map'); else out.add('map');
    return [...out];
  }
  // is this frame where the robot's lidar really is (within 1.5 cm)?
  mountOk(u, frame) {
    if (!frame) return false; const M = this.lookup(u.F(u.kin.root), frame); if (!M) return false;
    const T = u.kin.T, A = K3.mul(K3.inv(T[u.kin.root]), T.laser_link);
    return Math.hypot(M[3] - A[3], M[7] - A[7], M[11] - A[11]) < 0.015;
  }
  /* ---------- the terminal: a laptop on the robots' network, and ssh into each robot ---------- */
  pkgs() { return Object.assign({}, FLEET_TOOLS); }
  pkgsFor(host) { const u = this.unitOn(host); return u ? u.pkgs() : this.pkgs(); }
  termCtx() {
    const self = this, ctx = Object.assign(super.termCtx(), { host: 'laptop', prompt: 'learner@laptop:~$', hosts: this.units.map(u => u.host), ssh: (T, a) => this.ssh(T, a) });
    Object.defineProperty(ctx, 'pkgs', { get() { return self.pkgsFor(ctx.host); }, enumerable: true, configurable: true });
    Object.defineProperty(ctx, 'frames', { get() { return self.frames(); }, enumerable: true, configurable: true });
    return ctx;
  }
  setHost(T, host) {
    T.ctx.host = host; T.ctx.prompt = `learner@${host}:~$`;
    if (this.tp && this.tp.term() === T && this.tp.box && typeof $ === 'function') { const ps = $('.ps1', this.tp.box); if (ps) ps.textContent = T.ctx.prompt; }
  }
  ssh(T, a) {
    const p = (s, c) => T.print(s, c), c0 = a[0], here = T.ctx.host || 'laptop';
    if (c0 === 'hostname') return p(here);
    if (c0 === 'exit' || c0 === 'logout') {
      if (here === 'laptop') return p('[sim] This is the laptop\'s own shell, so there is nothing to log out of.', 'd');
      p('logout'); p(`Connection to ${here} closed.`); this.setHost(T, 'laptop'); return;
    }
    const args = a.slice(1).filter(x => !x.startsWith('-')), tgt = args[0];
    if (!tgt) return p('usage: ssh [-46AaCfGgKkMNnqsTtVvXxYy] [-l login_name] [-p port] destination [command [argument ...]]', 'e');
    const host = tgt.replace(/^[^@]*@/, '').replace(/\.local$/, ''), u = this.unitOn(host);
    if (here !== 'laptop') return p(`[sim] You are already logged in to ${here}. Type exit to go back to the laptop first.`, 'd');
    if (!u) return p(`ssh: Could not resolve hostname ${host}: Name or service not known`, 'e');
    if (args.length > 1) return p(`[sim] Open a shell first with \`ssh ${host}\`, then type the command there.`, 'd');
    p(`Welcome to ${host} (LIMO, ROS 2 Jazzy).\n * Installed here: limo_base, ydlidar_ros2_driver, orbbec_camera, robot_state_publisher, nav2_amcl,\n   and limo_bringup (limo_start.launch.py is this robot's bringup; it ran when the robot booted).\n * Type exit to go back to the laptop.\n\nLast login: ${new Date().toDateString()} from laptop.local`, 'o');
    this.setHost(T, host); this.event('ssh', host);
  }
  run(T, pkg, r) {
    const host = (T.ctx && T.ctx.host) || 'laptop', PK = this.pkgsFor(host), p = (s, c) => T.print(s, c);
    if (!pkg) return p('usage: ros2 run <package> <executable>', 'e');
    if (!PK[pkg]) { p(`Package '${pkg}' not found`, 'e'); if (host === 'laptop' && FLEET_ROBOT_PKGS[pkg]) p(`[sim] ${pkg} is installed on the robots, not on this laptop: ssh robot1 or ssh robot2 first.`, 'd'); return; }
    const exe = r[0]; if (!exe || !PK[pkg].includes(exe)) return p(exe ? 'No executable found' : 'usage: ros2 run <package> <executable>', 'e');
    const u = this.unitOn(host);
    if (u) { const D = u.procDefs(), key = Object.keys(D).find(k => D[k].pkg === pkg && D[k].exe === exe); if (key) return this.runOnRobot(T, u, key, SnoSim.rosArgs(r.slice(1))); }
    return super.run(T, pkg, r);
  }
  // a robot's own node started by hand: in the root namespace unless you give it one (-r __ns:=/robot1)
  runOnRobot(T, u, key, ra) {
    const nsr = SnoSim.nsRule(ra.remaps), node = u.procNode(key, nsr != null ? nsr : '', SnoSim.nodeRule(ra.remaps)), mine = u.procs[key] && u.procs[key].node === node;
    if (!mine && this.bus.nodes.has(node)) {
      const who = this.logOwner(node), by = who !== this ? `${who.host} runs it` : 'something else runs it';
      return T.print(`[sim] A node named ${node} is already on the graph (${by}). ROS 2 would start a second one with the same name, and then no ros2 command could tell them apart. Give this one its robot's namespace: --ros-args -r __ns:=/${u.host}`, 'e');
    }
    u.runProc(T, key, ra);
  }
  launch(T, pkg, r) {
    const host = (T.ctx && T.ctx.host) || 'laptop', PK = this.pkgsFor(host), p = (s, c) => T.print(s, c);
    if (!pkg || !r[0]) return p('usage: ros2 launch <package> <launch_file> [args...]', 'e');
    if (!PK[pkg]) { p(`Package '${pkg}' not found: "package '${pkg}' not found, searching: ['/opt/ros/jazzy']"`, 'e'); return; }
    const file = r[0];
    if (!PK[pkg].includes(file)) { p(`file '${file}' was not found in the share directory of package '${pkg}'`, 'e'); if (file === 'limo_start.launch.py') p('[sim] limo_start.launch.py starts a robot\'s drivers, so it is installed on the robots: ssh robot1 or ssh robot2 first.', 'd'); return; }
    const bad = r.slice(1).find(x => !x.includes(':=')); if (bad) return p(`Error: malformed launch argument '${bad}', expected format '<name>:=<value>'`, 'e');
    const args = Object.fromEntries(r.slice(1).map(x => { const i = x.indexOf(':='); return [x.slice(0, i), x.slice(i + 2)]; }));
    if (file === 'limo_start.launch.py') return this.bringup(T, this.unitOn(host), args);
    const ns = SnoSim.normNs(args.namespace || ''), u = this.units.find(x => x.ns === ns);
    if (!u) return p(ns ? `[ERROR] [launch]: [sim] There is no robot in namespace ${ns}. The robots are /robot1 and /robot2.` : '[ERROR] [launch]: [sim] Say which robot this is for: namespace:=robot1 or namespace:=robot2', 'e');
    const b = u.behaviors()[file]; if (!b) return p(`[ERROR] [launch]: ${file} is not simulated`, 'e');
    if (b.on()) return p(`[ERROR] [launch]: ${b.label} is already running for ${u.host} (switch it off in the Control tab or press Ctrl+C where you launched it)`, 'e');
    const pid = ++this.bus.pid;
    p(`[INFO] [launch]: All log files can be found below /home/learner/.ros/log/${host}\n[INFO] [launch]: Default logging verbosity is set to INFO`, 'd');
    b.set(true);
    b.nodes.forEach((n, i) => p(`[INFO] [${n.split('/').pop()}-${i + 1}]: process started with pid [${pid + i}]`));
    if (b.hello) p(b.hello.replace('/goal_pose', u.rt('goal_pose')).replace('/lane_error', u.rt('lane_error')).replace('/traffic_light', u.rt('traffic_light')), 'o');
    this.event('launch', { file, robot: u.host });
    T.proc = { name: 'launch', stop: () => b.set(false), after: '[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)\n' + b.nodes.map((n, i) => `[INFO] [${n.split('/').pop()}-${i + 1}]: process has finished cleanly [pid ${pid + i}]`).join('\n') };
    if (this.isCur()) SnoUI.refreshTab('control');
  }
  // limo_start.launch.py on a robot: its whole bringup, in the namespace you give (none by default)
  bringup(T, u, args) {
    const p = (s, c) => T.print(s, c), ns = SnoSim.normNs(args.namespace || '');
    const taken = FLEET_BRINGUP.map(k => u.procNode(k, ns)).find(n => this.bus.nodes.has(n) && !Object.values(u.procs).some(r => r.node === n));
    if (taken) return p(`[ERROR] [launch]: [sim] ${taken} is already on the graph, run by ${this.logOwner(taken).host || 'another machine'}. Two nodes with one name confuse every ros2 tool: launch with namespace:=${u.host}.`, 'e');
    const old = (this.tp ? this.tp.terms : []).find(t => t !== T && t.proc && t.proc.bringup === u);
    if (old) { old.proc = null; old.print(`[sim] ${u.host}'s bringup was launched again from another terminal.`, 'd'); if (old.ctx.ui) old.ctx.ui.termState(); }
    else if (FLEET_BRINGUP.some(k => u.procs[k] && !u.procs[k].T)) p(`[sim] Stopped ${u.host}'s own bringup (started when it booted) so this launch can take over.`, 'd');
    FLEET_BRINGUP.forEach(k => u.stopProc(k));
    const info = u.launchProcs(FLEET_BRINGUP, { ns, T });
    T.proc = { name: 'launch', bringup: u, stop: () => info.forEach(x => { const r = u.procs[x.key]; if (r && r.T === T) u.stopProc(x.key); }),
      after: '[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)\n' + info.map(x => `[INFO] [${x.label}]: process has finished cleanly [pid ${x.pid}]`).join('\n') };
    this.event('bringup', { robot: u.host, ns });
  }
  /* ---------- missions ---------- */
  event(type, data) {
    if (type === 'cmd' && data === 'node list') this.complete('f1');
    if (type === 'teleop_kb' && data) this.st.kb.add(data.node);
    if (type === 'tf_echo' && data) { const who = (f) => (String(f).match(/^(robot\d)\//) || [])[1]; const a = who(data.src), b = who(data.dst); if (a && b && a !== b) this.complete('f5'); }
  }
  unitEvent(u, type, data) {
    if (type === 'param' && data && u === this.units[1] && data.node === u.pn('base') && data.k === 'max_linear_speed' && +data.v <= 0.35 && +this.units[0].P0('max_linear_speed') >= 0.9) this.complete('f6');
  }
  missionTick() {
    const [a, b] = this.units, s = this.st, [d1, d2] = s.d;
    // f2: robot2 drives 1 m while robot1 stays within 5 cm of where it was
    if (!s.f2a || Math.hypot(a.x - s.f2a[0], a.y - s.f2a[1]) > 0.05) { s.f2a = [a.x, a.y]; s.f2 = 0; } else s.f2 += d2;
    if (s.f2 >= 1) this.complete('f2');
    if (a.st.cliDist >= 0.5) this.complete('f3');
    if (b.cmdLive(0.35) && s.kb.has(b.cmd.src)) s.f4 += d2; if (s.f4 >= 0.5) this.complete('f4');
    const lr = a.procs.lidar; if (lr && lr.T && !lr.opt.launched && lr.node === a.nn('/ydlidar_node') && +a.P(lr.node, 'range_max') <= 4.0 && this.mountOk(a, a.scanFrame)) this.complete('f7');
    // f8: your node keeps robot2 0.3 to 1 m from robot1 while robot1 travels 2 m
    const gap = Math.hypot(a.x - b.x, a.y - b.y); if (b.userDriving() && gap >= 0.3 && gap <= 1.0) s.f8 += d1; if (s.f8 >= 2) this.complete('f8');
  }
  // Fix it: the tickets are about robot2
  fixPos() { const b = this.units[1]; return [b.x, b.y]; }
  fixStats0() { return { joy2: 0 }; }
  fixTick(st, dt, d) { const b = this.units[1], tl = b._tele; if (tl && b.t - tl.last < 0.35 && (tl.vx || tl.vy || tl.wz) && b.cmdLive(0.35) && b.cmd.src === b.nn('/teleop_panel') && d < 0.5) st.joy2 += d; }
  /* ---------- driving and the view ---------- */
  select(i) {
    if (i === this.sel || !this.units[i]) return;
    this.unit().onKey(null, true, true); this.sel = i; this.event('select', this.unit().host);
    if (this.isCur()) { SnoUI.refreshTab('control'); SnoUI.renderTools(); }
  }
  onKey(e, up, release) {
    if (release) { this.units.forEach(u => u.onKey(null, true, true)); return false; }
    if ((e.key === '1' || e.key === '2') && !up) { this.select(+e.key - 1); return true; }
    return this.unit().onKey(e, up, false);
  }
  focusPos() { return this.unit().focusPos(); }
  focusYaw() { return this.unit().focusYaw(); }
  grabStart(hit) { const u = hit.obj.userData.unit; this.grabU = u || null; return u ? u.grabStart(hit) : super.grabStart(hit); }
  grabMove(t) { if (this.grabU) this.grabU.grabMove(t); else super.grabMove(t); }
  grabEnd() { if (this.grabU) this.grabU.grabEnd(); else super.grabEnd(); this.grabU = null; }
  tools() { const on = this.units[0].showRays !== false; return [['Lidar', 'radio', on, () => { this.units.forEach(u => { u.showRays = !on; }); }, 'Show both lidars, each drawn where TF puts its frame']]; }
  hud() {
    // no "-0" in the readout
    const f = (v, n) => { const t = v.toFixed(n); return /^-0\.?0*$/.test(t) ? t.slice(1) : t; }, [a, b] = this.units;
    return this.units.map(u => `<span><b style="color:${u.R.ui}">${u.host}</b>  x ${f(u.x, 2)}  y ${f(u.y, 2)}  θ ${f(u.th * 180 / Math.PI, 0)}°  v ${f(u.vx, 2)}</span>`).join('')
      + `<span>gap ${Math.hypot(a.x - b.x, a.y - b.y).toFixed(2)} m</span><span>light ${this.light.s}</span><span class="${a.bumping || b.bumping ? 'bump' : ''}">bumps ${a.bumps + b.bumps}</span>`;
  }
  buildScene(view, T) {
    this.view3 = view;
    this.units.forEach(u => {
      u.buildRobot(view, T, { ray: u.R.ray, path: parseInt(u.R.ui.slice(1), 16), goalM: u.R.goalM, pipLabel: `${u.host} front camera` });
      u.model.root.traverse(o => { o.userData.unit = u; });
      // its number on the top plate, so you can tell the robots apart from any angle
      const tex = snoTex(T, 96, 96, (g, w, hh) => { g.fillStyle = u.R.badge; g.beginPath(); g.arc(w / 2, hh / 2, w * 0.46, 0, 7); g.fill(); g.fillStyle = '#fff'; g.font = `800 ${Math.round(w * 0.62)}px Lexend, sans-serif`; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(u.host.slice(-1), w / 2, hh * 0.54); });
      const plate = new T.Mesh(new T.PlaneGeometry(0.085, 0.085), new T.MeshStandardMaterial({ map: tex, roughness: 0.6, transparent: true })); plate.position.set(-0.07, 0, 0.1235); plate.rotation.z = -Math.PI / 2; u.model.links.base_link.add(plate);
    });
    this.buildArena(view, T);
    view.onClick = (p) => { const A = this.A; if (p[0] < 0 || p[1] < 0 || p[0] > A.W || p[1] > A.H) return; this.unit().sendGoal(p[0], p[1]); Sound.play('tap'); this.event('click_goal', this.unit().host); };
  }
  drawFloor(g, w, hh) {
    LimoSim.prototype.drawFloor.call(this, g, w, hh);
    const s = w / this.A.W, X = (x) => x * s, Y = (y) => (this.A.H - y) * s, [x, y] = FLEET_ROBOTS[1].start;
    g.fillStyle = 'rgba(48,164,108,.35)'; g.beginPath(); g.arc(X(x), Y(y), 0.18 * s, 0, 7); g.fill();
  }
  sync(view) {
    this.units.forEach(u => u.sync(view));
    if (this.ballMesh) this.ballMesh.forEach((m, i) => { const M = this.balls[i].sys.T[0], q = K3.quat(M); m.position.set(M[3], M[7], M[11]); m.quaternion.set(q.x, q.y, q.z, q.w); });
    if (this.lamps) this.lamps.forEach(([c, m]) => { m.emissiveIntensity = this.light.s === c ? 1.6 : 0.05; });
  }
  cameraFrame(view) { this.units.forEach(u => u.cameraFrame(view)); }
  /* ---------- the Control tab ---------- */
  renderTab(tab, body) { if (tab === 'control') this.tabControl(body); }
  tabControl(body) {
    const u = this.unit(); u.speed = u.speed || 0.5;
    const w = h('div', { class: 'sno-ctl' });
    w.append(h('h4', { html: 'Robot <span>the joystick, W A S D and floor clicks drive it (keys 1, 2)</span>' }), snoSeg(this.units.map((x, i) => [String(i), x.host, 'drive']), String(this.sel), (v) => { this.select(+v); Sound.play('tap'); }, 'Robot to drive'));
    w.append(h('p', { class: 'sidecap', html: `The joystick here is node <code>${esc(u.nn('/teleop_panel'))}</code>, publishing <code>${esc(u.rt('cmd_vel'))}</code>. Only the robot whose base listens on that name moves.` }));
    w.append(h('h4', { html: `Motion mode <span>param <code>${esc(u.pn('base'))} motion_mode</code></span>` }), snoSeg(LIMO_MODES.map(m => [m[0], m[1], m[2]]), u.mode, (v) => { u.setMode(v); Sound.play('tap'); }, 'Motion mode'));
    const jw = h('div', { class: 'joy-wrap', html: `<div class="joy" role="application" aria-label="Joystick for ${u.host}: up/down drives, left/right turns"><div class="knob"></div></div>
      <div><div class="dpad"><button data-d="sl" aria-label="Strafe left"${u.mode === 'mecanum' ? '' : ' disabled'}>${icon('arrowL')}<small>slide</small></button><button data-d="f" aria-label="Forward">${icon('arrowU')}</button><button data-d="sr" aria-label="Strafe right"${u.mode === 'mecanum' ? '' : ' disabled'}>${icon('arrowR')}<small>slide</small></button><button data-d="l" aria-label="Turn left">${icon('replay')}</button><button data-d="s" aria-label="Stop">${icon('stop')}</button><button data-d="r" aria-label="Turn right" class="mirror">${icon('replay')}</button><span></span><button data-d="b" aria-label="Backward">${icon('arrowD')}</button><span></span></div>
      <div class="sliders" style="margin-top:12px"><div class="slider"><label for="fs${u.host}">speed</label><input id="fs${u.host}" type="range" min="0.1" max="1" step="0.05" value="${u.speed}"><output>${u.speed.toFixed(2)}</output></div></div></div>` });
    w.append(jw);
    const sp = $('input', jw); sp.addEventListener('input', () => { u.speed = +sp.value; $('output', jw).textContent = u.speed.toFixed(2); });
    snoJoystick($('.joy', jw), (fy, fx) => u.teleop(+(fy * u.speed).toFixed(3), 0, +(fx * 1.8).toFixed(3)), () => u.teleop(0, 0, 0));
    $$('.dpad button', jw).forEach(b => { const v = { f: [1, 0, 0], b: [-1, 0, 0], l: [0, 0, 1.4], r: [0, 0, -1.4], sl: [0, 0.7, 0], sr: [0, -0.7, 0], s: [0, 0, 0] }[b.dataset.d]; snoHold(b, () => { const ack = u.mode === 'ackermann' && (b.dataset.d === 'l' || b.dataset.d === 'r'); u.teleop((ack ? 0.35 : v[0]) * u.speed, v[1] * u.speed, v[2]); }, () => u.teleop(0, 0, 0)); });
    w.append(h('div', { class: 'twist-readout sno-read' }));
    w.append(h('h4', { html: `Autonomy for ${esc(u.host)} <span>the same launch files with namespace:=${esc(u.host)}</span>` }));
    w.append(snoSwitch('Navigation', u.beh.nav, (on) => u.setBeh('nav', on), `Node <code>${esc(u.nn('/navigator'))}</code>: A* on the map + pure pursuit. Click the floor or the map to send <code>${esc(u.rt('goal_pose'))}</code>.`));
    w.append(snoSwitch('Lane following', u.beh.lane, (on) => u.setBeh('lane', on), `Node <code>${esc(u.nn('/lane_follower'))}</code>: steers from <code>${esc(u.rt('lane_error'))}</code>, stops on red.`));
    const mm = h('div', { class: 'minimap-wrap', html: `<div class="mm-head"><b>Map</b><span>both robots and their scans, placed by TF · click to send ${esc(u.host)} a goal</span></div><canvas class="minimap" width="480" height="${Math.round(480 * this.A.H / this.A.W)}" aria-label="Map of the arena with both robots. Click to send the selected robot a navigation goal."></canvas>` });
    $('canvas', mm).addEventListener('click', (e) => { const r = e.target.getBoundingClientRect(), x = (e.clientX - r.left) / r.width * this.A.W, y = (1 - (e.clientY - r.top) / r.height) * this.A.H; u.sendGoal(x, y); Sound.play('tap'); this.event('click_goal', u.host); });
    w.append(mm);
    body.append(h('div', { class: 'lpad' }, w));
    this.tickTab('control');
  }
  tickTab(tab) {
    const root = SnoUI.root; if (!root || tab !== 'control') return;
    const el = $('.sno-read', root);
    if (el) el.innerHTML = this.units.map(u => {
      const t = u.rt('cmd_vel'), T = this.bus.topics.get(t), act = this.bus.active(t), m = T && T.last && (T.last.twist || T.last), subs = T ? T.subs.size : 0;
      return `<b style="color:${u.R.ui}">${esc(t)}</b> ${act ? `<span style="color:var(--term-green)">● from ${esc(T.lastFrom || '')}</span>` : '<span style="color:var(--term-dim)">○ idle</span>'}${subs ? '' : ' <span style="color:var(--term-yellow)">no subscriber</span>'}<br>linear.x <b>${m ? pyFloat(+(+m.linear.x).toFixed(2)) : '0.0'}</b>  angular.z <b>${m ? pyFloat(+(+m.angular.z).toFixed(2)) : '0.0'}</b>${u.beh.nav ? `  ·  nav <b>${esc(u.navState)}</b>` : ''}${u.beh.lane ? `  ·  lane_error <b>${u.laneErr == null ? 'lost' : u.laneErr.toFixed(3)}</b>` : ''}${u.procs.amcl ? `  ·  amcl <b>${u.amclUp() ? 'localized' : 'waiting'}</b>` : ''}${u.lastWarn ? `<br><span style="color:var(--term-yellow)">${esc(u.lastWarn)}</span>` : ''}`;
    }).join('<br>');
    const cv = $('.minimap', root); if (cv) this.drawMap(cv);
  }
  drawMap(cv) {
    const g = cv.getContext('2d'), W = cv.width, Hh = cv.height, A = this.A, s = W / A.W, X = (x) => x * s, Y = (y) => Hh - y * s, dark = SnoUI.view && SnoUI.view.dark, Wd = this.cw;
    g.fillStyle = dark ? '#1A2420' : '#F4F7F5'; g.fillRect(0, 0, W, Hh);
    g.fillStyle = dark ? '#5B6A64' : '#3A4642';
    for (let j = 0; j < Wd.gh; j++) for (let i = 0; i < Wd.gw; i++) if (Wd.occ[j * Wd.gw + i]) g.fillRect(i * Wd.res * s, Hh - (j + 1) * Wd.res * s, Wd.res * s + 0.5, Wd.res * s + 0.5);
    if (this.lane) { g.strokeStyle = dark ? 'rgba(245,183,0,.35)' : 'rgba(245,183,0,.6)'; g.lineWidth = 1.5; g.beginPath(); this.lane.forEach(([x, y], i) => { i ? g.lineTo(X(x), Y(y)) : g.moveTo(X(x), Y(y)); }); g.closePath(); g.stroke(); }
    const inc = 2 * Math.PI / 360;
    this.units.forEach((u, k) => {
      const c = u.R.ui;
      if (u.trail.length > 1) { g.strokeStyle = c; g.globalAlpha = 0.45; g.lineWidth = 2; g.beginPath(); u.trail.forEach(([x, y], i) => { i ? g.lineTo(X(x), Y(y)) : g.moveTo(X(x), Y(y)); }); g.stroke(); g.globalAlpha = 1; }
      if (u.path && u.navState !== 'arrived') { g.strokeStyle = c; g.lineWidth = 2.5; g.setLineDash([6, 4]); g.beginPath(); g.moveTo(X(u.x), Y(u.y)); u.path.slice(u.pi + 1).forEach(([x, y]) => g.lineTo(X(x), Y(y))); g.stroke(); g.setLineDash([]); }
      if (u.goal && u.navState !== 'arrived') { g.fillStyle = c; g.beginPath(); g.arc(X(u.goal.x), Y(u.goal.y), 5, 0, 7); g.fill(); }
      const O = u.scanOrigin(); if (O && u.showRays !== false) { g.fillStyle = c; for (let i = 0; i < 360; i += 2) { const r = u.ranges[i]; if (!Number.isFinite(r)) continue; const a = O[3] - Math.PI + i * inc; g.fillRect(X(O[0] + r * Math.cos(a)) - 1, Y(O[1] + r * Math.sin(a)) - 1, 2, 2); } }
      g.save(); g.translate(X(u.x), Y(u.y)); g.rotate(-u.th); g.fillStyle = c; g.strokeStyle = k === this.sel ? (dark ? '#fff' : '#111') : '#fff'; g.lineWidth = k === this.sel ? 2.5 : 1.5;
      g.beginPath(); g.rect(-LIMO_DIM.L / 2 * s, -LIMO_DIM.W / 2 * s, LIMO_DIM.L * s, LIMO_DIM.W * s); g.fill(); g.stroke();
      g.fillStyle = '#fff'; g.beginPath(); g.moveTo(LIMO_DIM.L / 2 * s, 0); g.lineTo(LIMO_DIM.L / 2 * s - 6, -4); g.lineTo(LIMO_DIM.L / 2 * s - 6, 4); g.fill();
      g.rotate(u.th); g.font = '700 11px Lexend, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(u.host.slice(-1), 0, 0); g.restore();
    });
  }
}
// the arena, its static obstacles and the balls are the same as LIMO's own
FleetSim.prototype.buildStatics = LimoSim.prototype.buildStatics;
FleetSim.prototype.buildArena = LimoSim.prototype.buildArena;
FleetSim.prototype.drawFloorExtra = LimoSim.prototype.drawFloorExtra;
FleetSim.prototype.ballCtl = LimoSim.prototype.ballCtl;
