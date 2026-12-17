// Two LIMOs in one world: namespaces keep the robots apart, frame prefixes keep their TF trees apart, amcl joins the
// trees at 'map', and the terminal is a laptop that can ssh into each robot. Every mission must be doable, every Fix it
// ticket must start broken and be fixed by the commands its hints give, and the Python tf2_ros must agree with the sim.
const { loadSims, makeSim, test, assert, run } = require('./harness');
const { spawnSync } = require('child_process');
const fs = require('fs'), os = require('os'), path = require('path');
const L = loadSims(), DT = 1 / 60;
const steps = (sim, sec, every) => { for (let i = 0; i < Math.round(sec / DT); i++) { if (every) every(i); sim.step(DT); } };
const fleet = () => makeSim(L, 'fleet');
// a terminal on the laptop: commands go through the same entry points as the app's terminal (ssh, ros2 run, ros2 launch)
const term = (sim) => { const T = { lines: [], proc: null, print(s) { T.lines.push(String(s)); }, stop() { if (T.proc) { const p = T.proc; T.proc = null; p.stop(); if (p.after) T.print(p.after); } } }; T.ctx = sim.termCtx(); T.ctx.ui = { termState() {} }; return T; };
const sh = (T, line) => {
  const a = line.trim().split(/\s+/);
  if (['ssh', 'exit', 'logout', 'hostname'].includes(a[0])) return T.ctx.ssh(T, a);
  assert(a[0] === 'ros2' && (a[1] === 'run' || a[1] === 'launch'), 'unsupported line ' + line);
  return a[1] === 'run' ? T.ctx.run(T, a[2], a.slice(3)) : T.ctx.launch(T, a[2], a.slice(3));
};
const out = (T) => T.lines.join('\n');
const said = (T, re) => re.test(out(T));
const nodes = (sim) => [...sim.bus.nodes.values()].filter(n => !n.hidden).map(n => n.name).sort();
const ROBOT_NODES = ['amcl', 'base_link_to_laser_link', 'camera/camera', 'lane_detector', 'limo_base', 'robot_state_publisher', 'ydlidar_node'];
// what `ros2 param set` does for a simulated node
const paramSet = (sim, node, k, v) => { const n = sim.bus.nodes.get(node), e = n && n.params.get(k); assert(e, `${node} has no parameter ${k}`); assert(!e.ro, `${k} is read-only`); e.v = v; const r = n.onParam ? n.onParam(k, v) : { ok: true }; assert(r.ok !== false, r.reason); };
// a node of yours (like one from the Code tab), publishing on a topic
const userPub = (sim, name, topic) => { const n = sim.bus.addNode(name, 'user', { user: true }); n.user = true; sim.bus.advertise(name, topic, 'geometry_msgs/msg/Twist'); return (vx, wz = 0) => sim.bus.publish(name, topic, 'geometry_msgs/msg/Twist', { linear: { x: vx, y: 0, z: 0 }, angular: { x: 0, y: 0, z: wz } }); };
const ticket = (id) => L.FIX_TICKETS.fleet.find(t => t.id === id);
const failing = (sim) => { const tk = L.SnoFix.ticket(sim); return tk.check(sim, sim.fix.stats).items.filter(x => !x[1]).map(x => x[0]); };
const open = (id) => { const sim = fleet(); L.SnoFix.start(sim, id); return sim; };
const logHas = (sim, re) => sim.logs.some(l => re.test(l[1]));
// messages published on a topic while the simulation runs (the bus's "active" is wall-clock time, too coarse here)
const count = (sim, topic) => { const T = sim.bus.topics.get(topic); return T ? T.count : 0; };
const during = (sim, sec, topics) => { const c0 = topics.map(t => count(sim, t)); steps(sim, sec); return topics.map((t, i) => count(sim, t) - c0[i]); };

/* ---------- two robots, one graph ---------- */
test('Both robots boot in their own namespaces, with prefixed frames joined at map', () => {
  const sim = fleet(); steps(sim, 2);
  const want = ['robot1', 'robot2'].flatMap(r => ROBOT_NODES.map(n => `/${r}/${n}`)).sort();
  assert(JSON.stringify(nodes(sim)) === JSON.stringify(want), `nodes: ${nodes(sim)}`);
  ['cmd_vel', 'odom', 'scan', 'imu', 'amcl_pose', 'camera/color/image_raw'].forEach(t => ['robot1', 'robot2'].forEach(r => assert(sim.bus.topics.has(`/${r}/${t}`), `missing /${r}/${t}`)));
  assert(!sim.bus.topics.has('/cmd_vel') && !sim.bus.topics.has('/scan'), 'nothing should use the plain names');
  const fr = sim.frames(); ['map', 'robot1/odom', 'robot1/base_link', 'robot1/laser_link', 'robot2/odom', 'robot2/base_footprint', 'robot2/camera_link'].forEach(f => assert(fr.includes(f), `missing frame ${f}`));
  assert(!fr.includes('base_link') && !fr.includes('odom'), 'no plain frame names');
  sim.units.forEach(u => assert(u.amclUp(), `${u.host}'s amcl is not localized`));
  const M = sim.lookup('robot2/base_link', 'robot1/base_link');
  assert(M && Math.abs(M[3] - 1.6) < 0.01 && Math.abs(M[7]) < 0.01, `robot1 seen from robot2: ${M && [M[3], M[7]]}`);
  // each odom frame starts at its robot's spawn point: only amcl's map -> odom relates them
  const o2 = sim.lookup('robot2/odom', 'robot2/base_footprint'); assert(o2 && Math.hypot(o2[3], o2[7]) < 0.02, 'robot2/odom should start under robot2');
  const m2 = sim.lookup('map', 'robot2/odom'); assert(m2 && Math.abs(m2[3] - 1.0) < 0.02, `map -> robot2/odom at ${m2 && m2[3]}`);
  return `${nodes(sim).length} nodes, ${fr.length} frames`;
});
test('A namespace keeps commands apart: /robot1/cmd_vel moves robot1 only, robot2\'s joystick moves robot2 only', () => {
  const sim = fleet(), [a, b] = sim.units, go = userPub(sim, '/tester', '/robot1/cmd_vel');
  steps(sim, 2, () => go(0.3)); go(0); steps(sim, 0.5);
  assert(a.x > 2.6 + 0.4 && Math.abs(b.x - 1.0) < 0.01, `robot1 ${a.x.toFixed(2)}, robot2 ${b.x.toFixed(2)}`);
  const ax = a.x; steps(sim, 2, () => b.teleop(0.3, 0, 0)); b.teleop(0, 0, 0); steps(sim, 0.5);
  assert(b.x > 1.4 && Math.abs(a.x - ax) < 0.01, `robot2 ${b.x.toFixed(2)}, robot1 moved ${(a.x - ax).toFixed(3)}`);
  assert(sim.bus.topics.get('/robot2/cmd_vel').pubs.has('/robot2/teleop_panel'), 'the joystick should be /robot2/teleop_panel');
});
test('Each lidar sees the other robot, as a 2D lidar would: only its lidar head', () => {
  const sim = fleet(), [a, b] = sim.units; steps(sim, 0.5);
  const front = Math.min(...b.ranges.slice(175, 186)), back = Math.min(...a.ranges.slice(0, 6).concat(a.ranges.slice(355)));
  assert(Math.abs(front - (1.6 - 0.036)) < 0.02, `robot2 sees robot1 at ${front}`);
  assert(Math.abs(back - (1.6 - 0.036)) < 0.02, `robot1 sees robot2 behind it at ${back}`);
  const arc = b.ranges.slice(170, 191).filter(r => r < 2).length; assert(arc >= 1 && arc <= 4, `the head is ${arc} rays wide`);
});
test('The robots collide with each other, and count it as a bump', () => {
  const sim = fleet(), [a, b] = sim.units;
  steps(sim, 6, () => b.teleop(0.5, 0, 0)); b.teleop(0, 0, 0); steps(sim, 0.5);
  assert(b.bumps >= 1, 'robot2 should have bumped into robot1');
  assert(b.x + 0.161 < a.x - 0.161 + 0.03, `robot2 drove through robot1 (${b.x.toFixed(2)} vs ${a.x.toFixed(2)})`);
  return `robot1 pushed to x ${a.x.toFixed(2)}`;
});

/* ---------- the laptop and ssh ---------- */
test('The laptop has no robot drivers; ssh robot1 opens a shell where they are installed, exit comes back', () => {
  const sim = fleet(), T = term(sim);
  sh(T, 'ros2 run limo_base limo_base_node'); assert(said(T, /Package 'limo_base' not found/) && said(T, /ssh robot1/), out(T));
  sh(T, 'ros2 launch limo_bringup limo_start.launch.py'); assert(said(T, /was not found in the share directory/), 'the bringup is not on the laptop');
  sh(T, 'ssh robot9'); assert(said(T, /Could not resolve hostname robot9/), 'unknown host');
  sh(T, 'ssh agilex@robot1.local'); assert(T.ctx.host === 'robot1' && T.ctx.prompt === 'learner@robot1:~$', `host ${T.ctx.host}`);
  assert(T.ctx.pkgs.limo_base && T.ctx.pkgs.nav2_amcl && T.ctx.pkgs.limo_bringup.includes('limo_start.launch.py'), 'robot packages on the robot');
  sh(T, 'ssh robot2'); assert(said(T, /already logged in to robot1/), 'no nested ssh');
  T.lines = []; sh(T, 'hostname'); assert(out(T) === 'robot1', out(T));
  sh(T, 'exit'); assert(T.ctx.host === 'laptop' && said(T, /Connection to robot1 closed/), 'exit');
  assert(!T.ctx.pkgs.limo_base, 'back on the laptop');
});
test('A node started by hand gets no namespace and none of the launch file\'s frames, and amcl notices', () => {
  const sim = fleet(), [a] = sim.units, T = term(sim); steps(sim, 1);
  sh(T, 'ssh robot1'); sh(T, 'ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node');
  assert(said(T, /Stopped the robot's own \/robot1\/ydlidar_node/), 'it should take over from the bringup\'s driver');
  assert(sim.bus.nodes.has('/ydlidar_node') && !sim.bus.nodes.has('/robot1/ydlidar_node'), `nodes ${nodes(sim)}`);
  const [plain, ns1] = during(sim, 4, ['/scan', '/robot1/scan']);
  assert(plain >= 35 && ns1 === 0, `scans: ${plain} on /scan, ${ns1} on /robot1/scan`);
  assert(sim.bus.topics.get('/scan').last.header.frame_id === 'laser_link', 'plain frame_id');
  assert(!a.amclUp() && !sim.lookup('map', 'robot1/base_link'), 'robot1 should lose the map: amcl gets no scans');
  T.stop(); sh(T, 'ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args -r __ns:=/robot1');
  assert(during(sim, 4, ['/robot1/scan'])[0] >= 35 && sim.bus.topics.get('/robot1/scan').last.header.frame_id === 'laser_link', 'namespaced, but the frame is still plain');
  assert(!a.amclUp() && logHas(sim, /\[robot1\.amcl\]: Message Filter dropping message: frame 'laser_link'/), 'amcl drops scans it cannot place');
  T.stop(); sh(T, 'ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args -r __ns:=/robot1 -p frame_id:=robot1/laser_link'); steps(sim, 3);
  assert(a.amclUp() && sim.lookup('map', 'robot1/base_link'), 'with its frame, robot1 is back on the map');
});
test('Two nodes with one name are refused; the bringup relaunches in a terminal and Ctrl+C stops it', () => {
  const sim = fleet(), T1 = term(sim), T2 = term(sim); steps(sim, 1);
  sh(T1, 'ssh robot2'); sh(T1, 'ros2 run limo_base limo_base_node'); assert(sim.bus.nodes.has('/limo_base'), 'robot2 runs /limo_base');
  sh(T2, 'ssh robot1'); sh(T2, 'ros2 run limo_base limo_base_node'); assert(said(T2, /already on the graph \(robot2 runs it\)/), out(T2));
  assert(!T2.proc && sim.units[0].procs.base.node === '/robot1/limo_base', 'robot1 keeps its base');
  T1.stop(); T1.lines = [];
  sh(T1, 'ros2 launch limo_bringup limo_start.launch.py namespace:=robot2');
  assert(said(T1, /Default logging verbosity/) && said(T1, /\[limo_base_node-3\] \[INFO\] \[[\d.]+\] \[robot2\.limo_base\]: LIMO base ready, listening on \/robot2\/cmd_vel/), out(T1));
  steps(sim, 3); assert(sim.units[1].amclUp() && sim.lookup('map', 'robot2/base_link'), 'the relaunched robot2 is complete');
  T1.stop(); assert(said(T1, /user interrupted with ctrl-c/) && !sim.units[1].procs.base, 'Ctrl+C stops the launched nodes');
  assert(!nodes(sim).some(n => n.startsWith('/robot2/') && n !== '/robot2/lane_detector'), `left: ${nodes(sim)}`);
  // no namespace: the robot comes up with plain names, like a single LIMO
  sh(T1, 'ros2 launch limo_bringup limo_start.launch.py'); steps(sim, 2);
  assert(sim.bus.nodes.has('/limo_base') && sim.bus.topics.get('/odom').last.header.frame_id === 'odom', 'plain bringup');
  sh(T2, 'ros2 launch limo_bringup limo_start.launch.py'); assert(said(T2, /already on the graph, run by robot2/), 'the second plain bringup clashes');
});
test('navigation.launch.py namespace:=robot1 from the laptop drives robot1 to a goal and leaves robot2 alone', () => {
  const sim = fleet(), [a, b] = sim.units, T = term(sim);
  sh(T, 'ros2 launch limo_bringup navigation.launch.py'); assert(said(T, /namespace:=robot1 or namespace:=robot2/), 'it must say which robot');
  sh(T, 'ros2 launch limo_bringup navigation.launch.py namespace:=robot1'); assert(sim.bus.nodes.has('/robot1/navigator') && said(T, /\/robot1\/goal_pose/), out(T));
  a.sendGoal(4.2, 0.625, 0); steps(sim, 12);
  assert(Math.hypot(a.x - 4.2, a.y - 0.625) < 0.1, `robot1 at ${a.x.toFixed(2)}, ${a.y.toFixed(2)}`);
  assert(Math.abs(b.x - 1.0) < 0.02, 'robot2 should not move');
  T.stop(); assert(!sim.bus.nodes.has('/robot1/navigator'), 'Ctrl+C ends navigation');
});

/* ---------- missions ---------- */
test('Missions f1 to f7 complete the way their text says', async () => {
  const sim = fleet(), [a, b] = sim.units, done = (id) => sim.done(id); L.S.sno.m = {};
  sim.missionApi.event('cmd', 'node list'); assert(done('f1'), 'f1');
  steps(sim, 4, () => b.teleop(0.3, 0, 0)); b.teleop(0, 0, 0); steps(sim, 0.4); assert(done('f2'), `f2 (${sim.st.f2.toFixed(2)} m)`);
  const cli = sim.bus.addNode('/_ros2cli_7', 'cli'); void cli; sim.bus.advertise('/_ros2cli_7', '/robot1/cmd_vel', 'geometry_msgs/msg/Twist');
  steps(sim, 3, (i) => { if (i % 6 === 0) sim.bus.publish('/_ros2cli_7', '/robot1/cmd_vel', 'geometry_msgs/msg/Twist', { linear: { x: 0.2, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }); });
  sim.bus.removeNode('/_ros2cli_7'); steps(sim, 0.8); assert(done('f3'), `f3 (${a.st.cliDist.toFixed(2)} m)`);
  const T = term(sim); sh(T, 'ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r __ns:=/robot2');
  assert(sim.bus.nodes.has('/robot2/teleop_twist_keyboard') && said(T, /publishing on \/robot2\/cmd_vel/), out(T));
  for (let k = 0; k < 30; k++) { T.proc.key('i'); steps(sim, 0.1); } T.stop(); steps(sim, 0.5); assert(done('f4'), `f4 (${sim.st.f4.toFixed(2)} m)`);
  sh(T, 'ros2 run tf2_ros tf2_echo robot2/base_link robot1/base_link'); await new Promise(r => setTimeout(r, 1150)); T.stop();
  assert(done('f5') && said(T, /- Translation: \[/), 'f5: ' + out(T).slice(-300));
  paramSet(sim, '/robot2/limo_base', 'max_linear_speed', 0.3); assert(done('f6'), 'f6');
  const T2 = term(sim); sh(T2, 'ssh robot1'); sh(T2, 'ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args -r __ns:=/robot1 -p range_max:=4.0'); steps(sim, 2);
  assert(!done('f7'), 'f7 must not pass while the scans carry a plain frame');
  T2.stop(); sh(T2, 'ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args -r __ns:=/robot1 -p range_max:=4.0 -p frame_id:=robot1/laser_link'); steps(sim, 2);
  assert(done('f7'), 'f7');
});
test('Mission f8: a follower keeps robot2 behind robot1 using TF while robot1 drives 2 m', () => {
  const sim = fleet(), [a, b] = sim.units; L.S.sno.m = {};
  const go = userPub(sim, '/follower', '/robot2/cmd_vel');
  // the template's controller, with the same TF lookup it does: robot1 seen from robot2
  const follow = () => { const M = sim.lookup('robot2/base_link', 'robot1/base_link'); if (!M) return; const d = Math.hypot(M[3], M[7]), br = Math.atan2(M[7], M[3]); go(Math.abs(br) < 0.8 ? Math.max(-0.2, Math.min(0.8, 2.0 * (d - 0.6))) : 0, Math.max(-1.5, Math.min(1.5, 2 * br))); };
  let gapMax = 0;
  // the node closes the gap first (robot1 waits), then robot1 drives at the Control tab's default speed (0.5 m/s)
  steps(sim, 3, (i) => { if (i % 6 === 0) follow(); });
  const near = Math.hypot(a.x - b.x, a.y - b.y); assert(near > 0.5 && near < 0.75, `robot2 should stop about 0.6 m behind, not ${near.toFixed(2)}`);
  steps(sim, 5, (i) => { if (i % 6 === 0) follow(); a.teleop(0.5, 0, 0); gapMax = Math.max(gapMax, Math.hypot(a.x - b.x, a.y - b.y)); });
  a.teleop(0, 0, 0);
  assert(sim.done('f8'), `f8: ${sim.st.f8.toFixed(2)} m followed, robot1 at ${a.x.toFixed(2)}, robot2 at ${b.x.toFixed(2)}`);
  return `gap stayed under ${gapMax.toFixed(2)} m`;
});

/* ---------- Fix it ---------- */
for (const tk of L.FIX_TICKETS.fleet) test(`Ticket "${tk.title}" starts with its fault`, () => {
  const sim = open(tk.id); steps(sim, 3, () => sim.units[1].teleop(0.4, 0, 0)); sim.units[1].teleop(0, 0, 0); steps(sim, 0.5);
  assert(!sim.fix.solved, 'solved itself'); const bad = failing(sim); assert(bad.length, 'every check already passes');
  return `still failing: ${bad.join(' · ').replace(/`/g, '')}`;
});
test('The fleet faults show up the way they would on real robots', () => {
  let sim = open('ns-lost'); steps(sim, 2);
  assert(sim.bus.nodes.has('/limo_base') && !sim.bus.nodes.has('/robot2/limo_base'), 'robot2\'s base escaped its namespace');
  const C2 = sim.bus.topics.get('/robot2/cmd_vel'); assert(!C2 || ![...C2.subs.keys()].some(n => /limo_base/.test(n)), 'no base listens on /robot2/cmd_vel');
  assert([...sim.bus.topics.get('/cmd_vel').subs.keys()].includes('/limo_base'), 'robot2\'s base listens on the plain /cmd_vel');
  const go = userPub(sim, '/tester', '/cmd_vel'), x0 = sim.units[1].x; steps(sim, 1.5, () => go(0.3)); assert(sim.units[1].x > x0 + 0.2, 'plain /cmd_vel drives robot2');
  sim = open('prefix'); steps(sim, 3);
  assert(sim.frames().includes('base_link') && !sim.lookup('map', 'robot2/base_link'), 'plain links, robot2 off the map');
  assert(!sim.units[1].scanOrigin() && logHas(sim, /\[robot2\.amcl\]: Message Filter dropping message: frame 'robot2\/laser_link'/), 'its scans cannot be placed');
  sim = open('wrong-eyes'); steps(sim, 3);
  const O = sim.units[1].scanOrigin(), r1 = sim.units[0];
  assert(O && Math.hypot(O[0] - r1.x, O[1] - r1.y) < 0.15, `robot2's scan is drawn at ${O && O.map(v => v.toFixed(2))}, robot1 is at ${r1.x.toFixed(2)}`);
  assert(!sim.units[1].amclUp(), 'robot2 is not localized');
});
const fixes = {
  'ns-lost': (sim, T) => { sh(T, 'ssh robot2'); sh(T, 'ros2 launch limo_bringup limo_start.launch.py namespace:=robot2'); },
  prefix: (sim, T) => { sh(T, 'ssh robot2'); sh(T, 'ros2 run robot_state_publisher robot_state_publisher --ros-args -r __ns:=/robot2 -p frame_prefix:=robot2/'); },
  'wrong-eyes': (sim, T) => { sh(T, 'ssh robot2'); sh(T, 'ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args -r __ns:=/robot2 -p frame_id:=robot2/laser_link'); },
};
for (const tk of L.FIX_TICKETS.fleet) test(`Ticket "${tk.title}" is fixed by its own fix`, () => {
  const sim = open(tk.id), T = term(sim); steps(sim, 1);
  assert(JSON.stringify([].concat(tk.fix)) === JSON.stringify(tk.id === 'ns-lost' ? ['ssh robot2', 'ros2 launch limo_bringup limo_start.launch.py namespace:=robot2'] : [].concat(tk.fix)), 'fix text');
  fixes[tk.id](sim, T);
  [].concat(tk.fix).forEach(f => assert(tk.hints.join(' ').includes(f.replace(/^ssh /, 'ssh ')), `the hints should mention ${f}`));
  steps(sim, 4, () => sim.units[1].teleop(0.4, 0, 0)); sim.units[1].teleop(0, 0, 0); steps(sim, 0.5);
  assert(sim.fix.solved, `still failing: ${failing(sim).join(' · ')}`);
});
test('Ticket "robot2 answers to the wrong name": restarting only the driver needs its frames too', () => {
  const sim = open('ns-lost'), T = term(sim); steps(sim, 1);
  sh(T, 'ssh robot2'); sh(T, 'ros2 run limo_base limo_base_node --ros-args -r __ns:=/robot2');
  steps(sim, 4, () => sim.units[1].teleop(0.4, 0, 0)); sim.units[1].teleop(0, 0, 0); steps(sim, 0.5);
  const bad = failing(sim); assert(!sim.fix.solved && bad.length === 1 && /map/.test(bad[0]), `failing: ${bad}`);
  T.stop(); sh(T, 'ros2 run limo_base limo_base_node --ros-args -r __ns:=/robot2 -p odom_frame:=robot2/odom -p base_frame:=robot2/base_footprint');
  steps(sim, 4, () => sim.units[1].teleop(0.4, 0, 0)); sim.units[1].teleop(0, 0, 0); steps(sim, 0.5);
  assert(sim.fix.solved, `still failing: ${failing(sim)}`);
});

/* ---------- the Python side: tf2_ros in the lab's rclpy agrees with the simulator ---------- */
test('tf2_ros (lab edition) chains the fleet\'s real /tf and /tf_static messages to the same answer as the simulator', async () => {
  const py = spawnSync('python3', ['--version']); if (py.status !== 0) return 'skipped: no python3';
  const sim = fleet(), msgs = []; sim.bus.addNode('/rec');
  sim.bus.subscribe('/rec', '/tf_static', 'tf2_msgs/msg/TFMessage', (m) => msgs.push(['s', m]));
  sim.bus.subscribe('/rec', '/tf', 'tf2_msgs/msg/TFMessage', (m) => msgs.push(['d', m]));
  await new Promise(r => setTimeout(r, 5));
  steps(sim, 3, () => { sim.units[0].teleop(0.2, 0, 0.6); sim.units[1].teleop(0.1, 0, -0.4); });
  const want = sim.lookup('robot2/base_link', 'robot1/laser_link');
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'tf2-'));
  fs.writeFileSync(path.join(dir, 'labbridge.py'), 'def post(*a, **k): pass\ndef post_bin(*a, **k): pass\n');
  fs.writeFileSync(path.join(dir, 'msgs.json'), JSON.stringify(msgs));
  fs.writeFileSync(path.join(dir, 'check.py'), `import json, math, sys
sys.path.insert(0, sys.argv[1])
exec(compile(open(sys.argv[2]).read(), 'pyshim.py', 'exec'), {'__name__': 'pyshim'})
import tf2_ros
from geometry_msgs.msg import TransformStamped
buf = tf2_ros.Buffer()
for kind, m in json.load(open(sys.argv[3])):
    for t in m['transforms']:
        x = TransformStamped()
        x.header.frame_id = t['header']['frame_id']; x.child_frame_id = t['child_frame_id']
        tr, q = t['transform']['translation'], t['transform']['rotation']
        x.transform.translation.x, x.transform.translation.y, x.transform.translation.z = float(tr['x']), float(tr['y']), float(tr['z'])
        x.transform.rotation.x, x.transform.rotation.y, x.transform.rotation.z, x.transform.rotation.w = float(q['x']), float(q['y']), float(q['z']), float(q['w'])
        (buf.set_transform_static if kind == 's' else buf.set_transform)(x, 'test')
t = buf.lookup_transform('robot2/base_link', 'robot1/laser_link', None)
tr = t.transform.translation
print(json.dumps([tr.x, tr.y, tr.z]))
try:
    buf.lookup_transform('robot2/base_link', 'robot3/base_link', None)
except tf2_ros.LookupException as e:
    print('lookup:', e)
`);
  const r = spawnSync('python3', [path.join(dir, 'check.py'), dir, path.join(__dirname, '..', 'src', 'pyshim.py'), path.join(dir, 'msgs.json')], { encoding: 'utf8' });
  fs.rmSync(dir, { recursive: true, force: true });
  assert(r.status === 0, r.stderr || r.stdout);
  const [line1, line2] = r.stdout.trim().split('\n'), got = JSON.parse(line1);
  const err = Math.hypot(got[0] - want[3], got[1] - want[7], got[2] - want[11]);
  assert(err < 0.01, `python ${got.map(v => v.toFixed(3))} vs sim ${[want[3], want[7], want[11]].map(v => v.toFixed(3))}`);
  assert(/robot3\/base_link" passed to lookupTransform argument source_frame does not exist/.test(line2), line2);
  return `${msgs.length} TF messages, agree within ${(err * 1000).toFixed(1)} mm`;
});
run();
