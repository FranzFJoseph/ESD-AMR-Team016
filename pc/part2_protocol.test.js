"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");
const { exitCommand, lineReceiver, mazeExitCommand, originCommand,
        parse, targetCommand } = require("./part2_protocol.js");

function dashboard() {
  const elements = new Map();
  const downloads = [];
  function element() {
    return {
      value: "", textContent: "", className: "", disabled: false,
      classList: { add() {}, remove() {}, toggle() {} }, addEventListener() {},
      insertRow: element, insertCell: element, click() { this.onclick?.(); },
    };
  }
  const document = {
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, element());
      return elements.get(id);
    },
    createElement: element,
  };
  let now = 100;
  const sandbox = {
    document, performance: { now() { return now; } }, TextEncoder, Blob,
    URL: {
      createObjectURL(blob) { downloads.push(blob); return "blob:test-download"; },
      revokeObjectURL() {},
    },
    window: { addEventListener() {} }, navigator: {}, requestAnimationFrame() {},
    setTimeout() {}, setInterval() {}, clearInterval() {},
  };
  vm.createContext(sandbox);
  vm.runInContext(fs.readFileSync(path.join(__dirname, "part2_protocol.js"), "utf8"), sandbox);
  const html = fs.readFileSync(path.join(__dirname, "map.html"), "utf8");
  vm.runInContext(html.match(/<script>([\s\S]*?)<\/script>/)[1], sandbox);
  return {
    run: script => vm.runInContext(script, sandbox),
    text: id => document.getElementById(id).textContent,
    downloads,
    setTime: time => { now = time; },
  };
}

test("GOTO formats assessment targets and fits a single default BLE payload", () => {
  assert.equal(targetCommand("0.00", "1.40"), "GOTO 0 1.4\r\n");
  assert.equal(targetCommand("-0.70", "0.70"), "GOTO -0.7 0.7\r\n");
  assert.equal(targetCommand("0.70", "-0.70"), "GOTO 0.7 -0.7\r\n");
  assert.equal(targetCommand("-2.999", "-2.999").length, 20);
  assert.throws(() => targetCommand("3.01", "0"));
  assert.throws(() => targetCommand("0\nSTOP", "0"));
  assert.throws(() => targetCommand("Infinity", "0"));
  assert.throws(() => targetCommand("", "0"));
});

test("mission framing retains timing, maze geometry, and path revision", () => {
  assert.equal(exitCommand("-2.8", "1.4"), "EXIT -2.8 1.4\r\n");
  assert.equal(exitCommand("0", "0"), "EXIT 0 0\r\n");
  assert.throws(() => exitCommand("3.501", "0"));
  assert.deepEqual(parse("M 2 0 1 2 -700 1400 30889 0 321 180 25 -1200 8"), {
    kind: "M", state: 2, reason: 0, roundTrip: 1, route: 2, exitX: -.7, exitY: 1.4,
    exitMs: 30889, returnMs: 0, scans: 321, matches: 180, shiftMm: 25, turnMdeg: -1200, residualMm: 8,
  });
  assert.deepEqual(parse("V 7 12"), { kind: "V", run: 7, revision: 12 });
  assert.deepEqual(parse("G 3 -140 70 1 021"), { kind: "G", size: 3, originMm: -140, cellMm: 70, row: 1, cells: "021" });
  assert.equal(parse("M 7 0 1 2 -700 1400 30889 0 321 180 25 -1200 8").state, 7);
  assert.deepEqual(parse("M 8 8 1 0 0 0 30889 0 321 180 25 -1200 8 -350 211"), {
    kind: "M", state: 8, reason: 8, roundTrip: 1, route: 0, exitX: 0, exitY: 0,
    exitMs: 30889, returnMs: 0, scans: 321, matches: 180, shiftMm: 25, turnMdeg: -1200, residualMm: 8,
    homeX: -.35, homeY: .211,
  });
  for (const line of ["G 3 -140 70 3 021", "G 3 -140 70 1 032", "G 3 -140 70 1 02",
    "V 0 -1", "M 9 0 1 2 -700 1400 30889 0 321 180 25 -1200 8",
    "M 8 8 1 0 0 0 30889 0 321 180 25 -1200 8 350"]) {
    assert.equal(parse(line), null);
  }
});

test("teacher grid commands use cell centres and origin ACK validates indices and headings", () => {
  assert.equal(originCommand("0", "1", "90"), "ORIGIN 0 1 90\r\n");
  assert.equal(originCommand("4", "4", "270"), "ORIGIN 4 4 270\r\n");
  assert.equal(mazeExitCommand("2", "3"), "EXIT 1.354 2.031\r\n");
  assert.equal(mazeExitCommand("0", "0"), "EXIT 0 0\r\n");
  assert.equal(mazeExitCommand("4", "4"), "EXIT 2.708 2.708\r\n");
  assert.throws(() => originCommand("0", "1", "45"));
  assert.throws(() => originCommand("0\nSTOP", "1", "90"));
  assert.throws(() => mazeExitCommand("-1", "4"));
  assert.throws(() => mazeExitCommand("5", "0"));
  assert.throws(() => mazeExitCommand("1.4", "2"));
  assert.deepEqual(parse("J 0 -1 -1 -1"), { kind: "J", revision: 0 });
  assert.deepEqual(parse("J 1 0 1 90"), { kind: "J", revision: 1, xCell: 0, yCell: 1, heading: 90 });
  for (const line of ["J 0 0 1 90", "J 2 -1 1 90", "J 2 4 5 90", "J 2 4 1 45", "J 4294967296 0 1 90"]) {
    assert.equal(parse(line), null);
  }
});

test("origin edits apply only after board ACK and reset previous map data once per revision", async () => {
  const { run, text, setTime } = dashboard();
  const writes = await run(`(async () => {
    const writes = [];
    btWrite = { properties: { writeWithoutResponse: true }, async writeValueWithoutResponse(bytes) {
      writes.push(String.fromCharCode(...bytes));
    } };
    st.connected = true;
    feedLine('J 0 -1 -1 -1');
    feedLine('P 350 600 900');
    feedLine('M 0 0 1 0 1400 2100 0 0 3 2 0 0 0');
    feedLine('G 3 -140 70 1 021');
    document.getElementById('btnKnownTrial').click();
    await document.getElementById('btnOrigin').onclick();
    return writes;
  })()`);
  assert.deepEqual(Array.from(writes), ["ORIGIN 0 1 90\r\n"]);
  assert.equal(run("st.pose.x"), .35);
  assert.equal(run("st.ogm.rows.size"), 1);
  assert.equal(run("document.getElementById('btnStart').disabled"), true);
  assert.match(text("dOrigin"), /等待固件确认起点/);
  run("st.pts.push({ x: 0, y: 0 }); st.grid.set('0,0', 5); st.bins[0] = 1000; feedLine('J 1 0 1 90');");
  assert.match(text("dOrigin"), /板端起点 \(0, 1\) 格 \(0.000, 0.677\) m.*等待新地图扫描/);
  assert.equal(run("st.ogm"), null);
  assert.equal(run("st.poseSample"), null);
  assert.equal(run("st.trail.length + st.pts.length + st.grid.size + st.bins[0]"), 0);
  assert.equal(run("st.pose.y"), 0.677);
  run("feedLine('P 0 700 900'); feedLine('G 3 -140 70 1 021'); feedLine('J 1 0 1 90');");
  assert.equal(run("st.ogm.rows.size"), 1);
  run("feedLine('M 0 0 1 0 1354 2031 0 0 1 0 0 0 0 0 677');");
  assert.equal(run("document.getElementById('btnStart').disabled"), true);
  run("feedLine('M 0 0 1 0 1354 2031 0 0 2 0 0 0 0 0 677');");
  assert.equal(run("document.getElementById('btnStart').disabled"), false);
  assert.match(text("dMission"), /出口 \(1.354, 2.031\) m · 格 \(2, 3\).*起点 \(0.000, 0.677\) m · 格 \(0, 1\)/);
  assert.doesNotMatch(text("dOrigin"), /等待新地图扫描/);

  await run(`document.getElementById('startXCell').value = '3';
    document.getElementById('originHeading').value = '270'; document.getElementById('btnOrigin').onclick()`);
  setTime(3101);
  run("expireOriginRequest();");
  assert.match(text("dOrigin"), /未收到新起点确认/);
  assert.equal(run("document.getElementById('btnStart').disabled"), true);
  run("feedLine('J 2 3 1 270');");
  assert.equal(run("st.pose.x"), 2.031);
  assert.equal(run("st.pose.th"), 270);
  assert.equal(run("st.ogm"), null);
  run("feedLine('J 0 -1 -1 -1');");
  assert.match(text("dOrigin"), /放在起点格中心/);
  assert.equal(run("st.pose.x"), 0);
});

test("drive diagnostics distinguish IMU calibration, link loss, and directional blind stop", () => {
  assert.deepEqual(parse("I 1 12 3 7 1"), { kind: "I", state: 1, ageMs: 12, errors: 3, mutexMisses: 7, recoveries: 1 });
  assert.equal(parse("I 1 -2 3 7 1"), null);
  const { run, text } = dashboard();
  run("feedLine('A 1 1 0 0 0 0 0 0'); feedLine('I 1 12 3 7 1');");
  assert.match(text("dDriveFault"), /静止标定/);
  assert.match(text("dDriveReadings"), /总线等待超时 7/);
  run("feedLine('I 0 59 4 7 1');");
  assert.match(text("dDriveFault"), /等待 IMU 连续采样/);
  run("feedLine('A 1 1 10 1 0 0 0 0');");
  assert.match(text("dDriveFault"), /行驶方向缺少雷达回波/);
});

test("legacy path fault displays timeout only for the matching timed-out mission", () => {
  const { run, text, setTime } = dashboard();
  run("feedLine('N 1 4 1400 2100 0 0'); feedLine('A 1 1 1 1 0 0 0 0');");
  assert.match(text("dDriveFault"), /目标坐标或路径无效/);
  run("feedLine('M 6 5 1 0 1400 2100 0 0 1742 573 0 0 0 2800 0');");
  assert.match(text("dDriveFault"), /任务超时/);
  assert.match(text("dMission"), /任务超时/);

  run("feedLine('N 2 4 1400 2100 0 0'); feedLine('A 2 1 1 1 0 0 0 0');");
  assert.match(text("dDriveFault"), /目标坐标或路径无效/);
  run("feedLine('M 6 5 1 0 1400 2100 0 0 1800 573 0 0 0'); feedLine('A 2 1 3 1 0 0 0 0');");
  assert.match(text("dDriveFault"), /故障 3.*导航超时/);
  setTime(3200);
  run("feedLine('N 2 4 1400 2100 0 0'); feedLine('A 2 1 1 1 0 0 0 0');");
  assert.match(text("dDriveFault"), /目标坐标或路径无效/);
});

test("mission dashboard draws mapped rows and replaces obsolete waypoints", () => {
  const { run, text, setTime } = dashboard();
  run("feedLine('M 2 0 1 2 -700 1400 30889 0 321 180 25 -1200 8'); feedLine('G 3 -140 70 1 021');");
  assert.match(text("dMission"), /到达出口.*往返.*-0.700, 1.400.*30.89 s/);
  assert.match(text("dMapping"), /321 圈.*180 次.*-1.20°.*1\/3 行/);
  const cells = run("st.map.zoom = 100; const cells = []; drawOccupancy({fillRect(...args) { cells.push(args); }}, 200, 200, st.ogm); cells;");
  assert.deepEqual(Array.from(cells, cell => Array.from(cell, Math.round)), [[93, 100, 7, 7], [100, 100, 7, 7]]);
  run("feedLine('N 7 1 0 1400 0 5'); feedLine('V 7 12'); feedLine('W 7 4 0 1000'); feedLine('V 7 12');");
  assert.equal(run("st.waypoints.size"), 1);
  run("feedLine('V 8 13'); feedLine('V 7 13'); feedLine('W 7 0 1000 1000');");
  assert.equal(run("st.waypoints.size"), 1);
  assert.equal(run("st.waypoints.has(4)"), false);
  assert.equal(run("st.waypoints.get(0).x"), 1);
  setTime(3200);
  run("feedLine('U 3100 4300 8192 14 0'); updateMission();");
  assert.match(text("dMission"), /遥测已过期/);
  run("feedLine('M 0 0 1 0 -700 1400 0 0 2 0 0 0 0');");
  assert.equal(run("st.ogm"), null);

  // Arrival telemetry can report idle even when the last travelled segment was in reverse.
  run(`feedLine('N 8 1 0 0 1 2'); feedLine('W 8 0 0 400'); feedLine('W 8 1 0 0');
    feedLine('O 1 0 950 0 10000 -1 2 11072'); feedLine('N 8 2 0 0 2 2');
    feedLine('O 1 0 950 0 10000 -1 0 11072'); feedLine('P 0 10 900');`);
  assert.match(text("dNav"), /航向差 0.0°/);
  run(`feedLine('N 9 1 0 400 1 2'); feedLine('W 9 0 0 0'); feedLine('W 9 1 0 400');
    feedLine('O 1 0 950 0'); feedLine('N 9 2 0 400 2 2'); feedLine('P 0 390 900');`);
  assert.match(text("dNav"), /航向差 0.0°/);
});

test("mission near stop waits for replanning without presenting a terminal pose", () => {
  const { run, text } = dashboard();
  run(`feedLine('N 2 7 -350 211 0 0'); feedLine('A 2 1 8 1 35 31 0 0');
    feedLine('P 0 366 1072'); feedLine('O 1 1 394 398 12154 12902 0 11072');`);
  assert.match(text("dNav"), /估计终点/);
  assert.match(text("dDriveFault"), /不会自动继续/);
  run("feedLine('M 8 8 1 0 0 0 3310 0 687 41 0 0 0 -350 211');");
  assert.match(text("dMission"), /正在重新规划路线.*出口 \(0.000, 0.000\).*起点 \(-0.350, 0.211\)/);
  assert.match(text("dNav"), /近处障碍停车.*重新规划/);
  assert.doesNotMatch(text("dNav"), /估计终点/);
  assert.match(text("dDriveFault"), /398 mm.*等待新雷达扫描/);
  run("feedLine('N 2 7 -350 211 0 0'); feedLine('P 0 367 1072');");
  assert.equal(run("st.terminalPose"), null);
  run("feedLine('A 2 1 10 1 35 31 0 0');");
  assert.match(text("dDriveFault"), /行驶方向缺少雷达回波.*等待新雷达扫描/);
  run("feedLine('M 6 9 1 0 0 0 3310 0 710 42 0 0 0 -350 211');");
  assert.match(text("dMission"), /任务失败.*未找到能避开近障的可通行路线/);
  assert.match(text("dDriveFault"), /不会自动继续/);
});

test("mission controls transmit the configured command and honor confirmations", async () => {
  const { run } = dashboard();
  const result = await run(`(async () => {
    const writes = [];
    const prompts = [];
    let confirmed = false;
    window.confirm = prompt => { prompts.push(prompt); return confirmed; };
    btWrite = { properties: { writeWithoutResponse: true }, async writeValueWithoutResponse(bytes) {
      writes.push(String.fromCharCode(...bytes));
    } };
    st.connected = true;
    feedLine('M 0 0 1 0 0 0 0 0 3 2 0 0 0 -350 211');
    const startDisabled = document.getElementById('btnStart').disabled;
    document.getElementById('exitXCell').value = '2';
    document.getElementById('exitYCell').value = '3';
    document.getElementById('btnExit').click(); await Promise.resolve();
    document.getElementById('btnStart').click(); await Promise.resolve();
    confirmed = true;
    document.getElementById('btnStart').click(); await Promise.resolve();
    document.getElementById('btnHome').click(); await Promise.resolve();
    document.getElementById('btnMode').click(); await Promise.resolve();
    document.getElementById('btnStop').click(); await Promise.resolve();
    feedLine('M 8 8 1 0 0 0 3310 0 687 41 0 0 0 -350 211');
    const recovering = ['btnStart', 'btnGoto', 'btnStop'].map(id => document.getElementById(id).disabled);
    return { writes, prompts, startDisabled, recovering };
  })()`);
  assert.deepEqual(Array.from(result.writes), ["EXIT 1.354 2.031\r\n", "START\r\n", "HOME\r\n", "MODE\r\n", "STOP\r\n"]);
  assert.match(result.prompts[0], /当前.*任务起点/);
  assert.match(result.prompts[2], /返回任务起点 \(-0.350, 0.211\)/);
  assert.equal(result.startDisabled, false);
  assert.deepEqual(Array.from(result.recovering), [true, true, false]);
});

test("navigation target, waypoint and diagnostics lines retain exact signed units", () => {
  assert.deepEqual(parse("N 1 2 700 -700 19 19"), {
    kind: "N", run: 1, state: 2, x: .7, y: -.7, index: 19, total: 19,
  });
  assert.deepEqual(parse("W 1 12 -700 -1000"), { kind: "W", run: 1, index: 12, x: -.7, y: -1 });
  assert.equal(parse("N 0 5 0 0 0 0").state, 5);
  assert.equal(parse("N 1 6 0 1400 0 15").state, 6);
  assert.deepEqual(parse("T imu 502 10007 257"), { kind: "T", task: "imu", count: 502, periodUs: 10007, maxUs: 257 });
  assert.deepEqual(parse("D 1 2 3 4 5 6 7"), { kind: "D", values: [1, 2, 3, 4, 5, 6, 7] });
  for (const line of ["T typo 2 0 0", "W 1 -2 0 0", "N 1 2 0 0 4 3", "D 0 0 0 0 0 -1 0", "T imu 1.5 1 1"]) {
    assert.equal(parse(line), null);
  }
});

test("BLE serial reassembly handles partial CRLF and graceful overflow recovery", () => {
  const received = [];
  const feed = lineReceiver(line => received.push(line));
  feed("P -2");
  feed(" 3 4\r\nN 1");
  feed(" 2 700 -700 19 19\r");
  feed("\n" + "z".repeat(600) + "partial");
  feed("\r\nT pose 7 10000 84");
  feed("\n");
  assert.deepEqual(received, ["P -2 3 4", "N 1 2 700 -700 19 19", "T pose 7 10000 84"]);
});

test("drive diagnostics preserve signed ticks and PWM and validate profile flags", () => {
  assert.deepEqual(parse("A 17 1 6 1 -121 14 -432 873"), {
    kind: "A", run: 17, drive: 1, fault: 6, imuReady: 1,
    leftTicks: -121, rightTicks: 14, leftPwm: -432, rightPwm: 873,
  });
  assert.equal(parse("A 1 0 0 0 0 0 0 0").drive, 0);
  assert.equal(parse("A 1 2 0 0 0 0 0 0"), null);
  assert.equal(parse("A 1 1 0 -1 0 0 0 0"), null);
  assert.equal(parse("A 1 1 0 1 0 0 0"), null);
});

test("LiDAR stops retain a terminal navigation state and distinct causes", () => {
  const { lidarStopState, lidarStops } = require("./part2_protocol.js");
  assert.equal(parse("N 17 7 0 1400 5 14").state, lidarStopState);
  assert.equal(parse("N 17 8 0 1400 5 14"), null);
  for (const reason of [8, 9]) {
    const report = parse("A 17 1 " + reason + " 1 222 220 0 0");
    assert.equal(report.fault, reason);
    assert.match(lidarStops[report.fault].hint, /重新发送行驶指令/);
  }
  assert.match(lidarStops[8].title, /近处障碍/);
  assert.match(lidarStops[8].hint, /车身周围/);
  assert.match(lidarStops[9].title, /过期/);
});

test("obstacle telemetry distinguishes raw nearest and latched stop measurements", () => {
  assert.deepEqual(parse("O 1 0 517 247"), { kind: "O", fresh: 1, blocked: 0, nearestMm: 517, stopMm: 247 });
  assert.deepEqual(parse("O 0 0 0 0"), { kind: "O", fresh: 0, blocked: 0, nearestMm: 0, stopMm: 0 });
  assert.equal(parse("O 1 2 300 300"), null);
  assert.equal(parse("O 1 1 -300 300"), null);
  assert.equal(parse("O 1 1 300"), null);
});

test("extended obstacle telemetry keeps a zero bearing valid and aligns with the measured front", () => {
  const { lidarMotions, relativeBearingQ6 } = require("./part2_protocol.js");
  assert.deepEqual(parse("O 1 1 344 250 0 640 2 23039"), {
    kind: "O", fresh: 1, blocked: 1, nearestMm: 344, stopMm: 250,
    nearestQ6: 0, stopQ6: 640, motion: 2, frontQ6: 23039,
  });
  assert.equal(parse("O 0 0 0 0 -1 -1 0 -1").frontQ6, -1);
  assert.equal(lidarMotions[2], "倒车");
  assert.equal(relativeBearingQ6(0, 23039), 1);
  assert.equal(relativeBearingQ6(23039, 0), 23039);
  assert.equal(relativeBearingQ6(0, -1), null);
  assert.equal(relativeBearingQ6(0, undefined), null);
  assert.equal(parse("O 1 1 344 250 23040 640 2 0"), null);
  assert.equal(parse("O 1 1 344 250 0 -2 2 0"), null);
  assert.equal(parse("O 1 1 344 250 0 640 5 0"), null);
  assert.equal(parse("O 1 1 344 250 0"), null);
});

test("control telemetry keeps signed wheel speeds, headings and bias in raw units", () => {
  assert.deepEqual(parse("C 17 -120 80 -104 67 -1799 1784 -123 1"), {
    kind: "C", run: 17, leftRef: -120, rightRef: 80, leftActual: -104, rightActual: 67,
    gyroYaw10: -1799, fusedYaw10: 1784, biasMdps: -123, brake: 1,
  });
  assert.equal(parse("C 0 0 0 0 0 0 0 0 0").brake, 0);
  assert.equal(parse("C -1 0 0 0 0 0 0 0 0"), null);
  assert.equal(parse("C 1 0 0 0 0 0 0 0 2"), null);
  assert.equal(parse("C 1 0 0 0 0 0 0 0"), null);
  assert.equal(parse("C 1 0.1 0 0 0 0 0 0 0"), null);
});

test("planner diagnostic packets validate cells and are appended to the downloaded CSV", async () => {
  const north = "K 17 65552 920 18 23 0 local_route_outside_branch";
  const confirmed = "K 17 65672 921 18 23 1 wall_confirmed";
  const unselected = "K 17 66000 925 18 -1 -1 wait_stationary_scan";
  assert.deepEqual(parse(north), {
    kind: "K", run: 17, boardMs: 65552, scans: 920, current: 18, next: 23, wall: 0,
    reason: "local_route_outside_branch",
  });
  for (const packet of ["K 17 0 1 25 23 0 no_branch", "K 17 0 1 18 -1 0 no_branch",
                        "K 17 0 1 18 23 -1 wall_confirmed", "K 17 -1 1 18 23 0 wait_map",
                        "K 17 0 1 18 23 0", "K 17 0 1 18 23 0 bad,reason"]) {
    assert.equal(parse(packet), null);
  }
  const { run, downloads } = dashboard();
  run("document.getElementById('btnRec').click();");
  run(`const receive = Part2Protocol.lineReceiver(feedLine);
       receive(${JSON.stringify(north.slice(0, 22))});
       receive(${JSON.stringify(north.slice(22) + "\r\n" + confirmed + "\r\n")});
       receive(${JSON.stringify(unselected + "\r\n")});
       document.getElementById('btnRec').click();`);
  const [header, ...rows] = (await downloads[0].text()).trim().split("\n").map(row => row.split(","));
  const fields = ["plan_board_ms", "plan_scans", "plan_current_x", "plan_current_y",
                  "plan_next_x", "plan_next_y", "plan_wall_confirmed", "plan_reason"];
  const offset = header.indexOf("plan_board_ms");
  assert.deepEqual(header.slice(offset, offset + fields.length), fields);
  assert.equal(rows.length, 3);
  assert.equal(rows[0][header.indexOf("run")], "17");
  for (const row of rows) {
    assert.equal(row.length, header.length);
    assert.equal(row[2], "plan_diagnostic");
  }
  assert.deepEqual(rows.map(row => row.slice(offset, offset + fields.length)), [
    ["65552", "920", "3", "3", "3", "4", "0", "local_route_outside_branch"],
    ["65672", "921", "3", "3", "3", "4", "1", "wall_confirmed"],
    ["66000", "925", "3", "3", "", "", "", "wait_stationary_scan"],
  ]);
});

test("corner recovery and terminal refusal are visible and logged", async () => {
  const { run, text, downloads } = dashboard();
  run("document.getElementById('btnRec').click();");
  const cases = [["paired_route_queued","连续停点"],["turn_map_rechecked","复核旧墙格"],
                 ["turn_verified_queued","低速转向"],["turn_retreat_queued","沿来路短倒"],
                 ["turn_rear_unobserved","禁止倒车"],["turn_recovery_limit","已停车"]];
  for (const [reason, label] of cases) {
    run("feedLine('K 1 2400 651 13 12 0 " + reason + "');");
    assert.ok(text("dLastPlan").includes(label));
  }
  run("document.getElementById('btnRec').click();");
  const [header,...rows] = (await downloads[0].text()).trim().split("\n").map(line => line.split(","));
  assert.deepEqual(rows.map(row => row[header.indexOf("plan_reason")]), cases.map(c => c[0]));
});

test("autonomous pots, committed yaw and last planner rejection are visible without CSV", async () => {
  const { run, text, downloads } = dashboard();
  for (const bad of ["Q 1 0 0 120 60 0", "Q 1 3301 0 120 60 0 0",
                     "Q 1 0 0 301 60 0 0", "Q 1 0 0 120 86 0 0"])
    assert.equal(parse(bad), null);
  run("feedLine('Q 2000 209 348 131 63 2 -1250'); feedLine('K 17 2000 22 24 23 0 start_turn_clearance');");
  assert.match(text("dSpeedLimits"), /OT1 直行 131.*OT2 原地转向 63.*2 次.*-1.25°/);
  assert.match(text("dLastPlan"), /\(4,4\) → \(3,4\).*转身净空不足/);
  run("document.getElementById('btnRec').click(); feedLine('Q 2400 1650 1650 210 73 3 1780'); document.getElementById('btnRec').click();");
  const [header, row] = (await downloads[0].text()).trim().split("\n").map(line => line.split(","));
  assert.equal(row[2], "speed_limits");
  assert.equal(row.length, header.length);
  assert.deepEqual(row.slice(header.indexOf("speed_board_ms")), ["2400","1650","1650","210","73","3","1780"]);
  run("resetNavigation();");
  assert.equal(text("dLastPlan"), "");
  assert.match(text("dSpeedLimits"), /等待/);
});

test("plan stack minimum, reset and overflow reach the dashboard and CSV", async () => {
  for (const bad of ["U 1 8193 8192 4 0", "U 1 2 3 4 9", "U 1 -1 8192 0 0", "U 1 3 4 5"])
    assert.equal(parse(bad), null);
  const { run, text, downloads } = dashboard();
  run("document.getElementById('btnRec').click(); feedLine('U 42500 3728 8192 4 1'); document.getElementById('btnRec').click();");
  assert.match(text("dPlanStack"), /3728 \/ 8192.*0x4.*上次栈溢出 规划/);
  const [header, row] = (await downloads[0].text()).trim().split("\n").map(line => line.split(","));
  assert.equal(row.length, header.length);
  assert.equal(row[2], "plan_stack");
  assert.equal(row[header.indexOf("plan_stack_min_free_bytes")], "3728");
  const offset = header.indexOf("stack_board_ms");
  assert.deepEqual(row.slice(offset, offset + 5), ["42500", "3728", "8192", "4", "1"]);
});

test("control dashboard matches runs, marks brake output, expires data, and records CSV", () => {
  const { run, text, setTime } = dashboard();
  run("st.rec=true; feedLine('N 17 1 0 1400 1 14'); feedLine('A 17 1 0 1 50 50 0 0');");
  run("feedLine('C 16 0 0 0 0 0 0 0 1');");
  assert.match(text("dControlReadings"), /等待本次行驶/);
  assert.doesNotMatch(text("dDriveReadings"), /主动制动/);
  run("feedLine('C 17 0 0 42 -17 903 899 -123 1');");
  assert.match(text("dControlReadings"), /目标 0 \/ 0 mm\/s，实测 42 \/ -17 mm\/s/);
  assert.match(text("dControlReadings"), /90.3°，融合航向 89.9°.*-0.123°\/s.*主动制动/);
  assert.match(text("dDriveReadings"), /驱动指令 PWM L\/R \(‰\) 0 \/ 0/);
  assert.match(text("dControlReadings"), /主动制动，电桥双输入高电平/);
  const rows = run("st.recRows.map(row=>row.split(','))");
  const sample = rows.find(row => row[2] === "control" && row[6] === "17");
  assert.deepEqual(Array.from(sample.slice(run("3 + CSV_CONTROL_OFFSET"), run("3 + CSV_I2C_OFFSET"))),
    ["0", "0", "42", "-17", "903", "899", "-123", "1"]);
  assert.equal(sample.length, run("CSV_HEADER.length"));
  run("feedLine('N 18 1 700 700 0 14');");
  assert.match(text("dControlReadings"), /等待本次行驶/);
  run("feedLine('C 18 140 160 138 159 900 902 12 0');");
  assert.match(text("dControlReadings"), /目标 140 \/ 160/);
  assert.doesNotMatch(text("dDriveReadings"), /主动制动/);
  // Control frames allow 6 s from the last C at 100 ms. U must not renew C.
  setTime(6100);
  run("updateControlStatus();");
  assert.match(text("dControlReadings"), /目标 140 \/ 160/);
  setTime(6101);
  run("feedLine('U 6101 4300 8192 14 0');");
  run("updateControlStatus(); updateDriveStatus();");
  assert.match(text("dControlReadings"), /过期/);
  assert.doesNotMatch(text("dDriveReadings"), /主动制动/);
  run("resetNavigation();");
  assert.equal(text("dControlReadings"), "等待轮速与航向诊断");
});

test("world map projects native clockwise bearings through measured front and CCW heading", () => {
  const { run } = dashboard();
  run("feedLine('P 0 0 900');feedLine('O 1 0 1000 0 11072 -1 1 11072');");
  const checkPoint = (bin, x, y) => {
    const point = run("st.pts=[];st.bins.fill(0);st.bins[" + bin + "]=1000;onSweepDone();st.pts[0]");
    // The 5-degree transmitted bins use their centres, at 172.5, 262.5 and 82.5 degrees.
    assert(Math.abs(point.x - x) < 0.01, "world X for bin " + bin);
    assert(Math.abs(point.y - y) < 0.01, "world Y for bin " + bin);
  };
  checkPoint(34, 0, 1);
  checkPoint(52, 1, 0);
  checkPoint(16, -1, 0);
  checkPoint(70, 0, -1);

  run("feedLine('O 1 0 1000 0');");
  const legacy = run("st.pts=[];st.bins.fill(0);st.bins[0]=1000;onSweepDone();st.pts[0]");
  assert(Math.abs(legacy.x + Math.sin(2.5 * Math.PI / 180)) < 1e-9);
  assert(Math.abs(legacy.y - Math.cos(2.5 * Math.PI / 180)) < 1e-9);
});

test("forward telemetry moves up the map and reverse is shown as negative speed", () => {
  const { run, setTime } = dashboard();
  run("st.map.zoom = 100; feedLine('P 0 0 900');");
  setTime(200);
  run("feedLine('P 0 12 900');");
  assert.equal(run("worldToScreen(st.pose, 200, 200).y"), 98.8);
  assert.equal(run("st.pose.v"), 120);
  setTime(300);
  run("feedLine('P 0 7 900');");
  assert.equal(run("st.pose.v"), -50);
  setTime(400);
  run("feedLine('P 0 7 960');");
  assert.equal(run("st.pose.w"), 60);
});

test("uses the board footprint, offset lidar origin and projected stop echo", () => {
  const packet = "H 66 130 99 189 24 0 330 350 200";
  assert.equal(parse(packet).clearanceMm, 189);
  assert.equal(parse("H 66 130 -99 189 24 0 330 350 200"), null);
  const { run, text } = dashboard();
  run(`feedLine('${packet}'); feedLine('N 2 1 0 400 0 1'); feedLine('P 16 198 1037');
       feedLine('O 1 1 392 398 13203 12973 1 11072');`);
  assert.match(text("dFootprint"), /198 × 196 mm.*189 mm/);
  assert.equal(run("st.stopPoint.pose.y"), 0.198);
  assert.equal(run("st.stopPoint.distanceMm"), 398);
  assert(Math.abs(run("lidarPosition(0, 0, Math.PI / 2, st.footprint).y") - 0.024) < 1e-9);
  const shapes = run(`const rectangles = []; const circles = [];
    const ctx = {setLineDash(){}, beginPath(){}, fill(){}, stroke(){}, fillRect(){},
      moveTo(){}, lineTo(){}, strokeRect(...p){rectangles.push(p);}, arc(x,y,r){circles.push(r);}};
    drawFootprint(ctx, st.footprint, 1000);
    drawStopGuard(ctx, st.footprint, 1000, st.stopPoint); [rectangles, circles]`);
  assert.deepEqual(Array.from(shapes[0], r => Array.from(r)), [[-130,-99,196,198],[24,-200,350,400]]);
  assert.deepEqual(Array.from(shapes[1]), [189,2.5,330]);
  run(`feedLine('N 2 7 0 400 0 1'); feedLine('M 8 8 1 0 0 400 0 0 300 33 0 0 0');
       feedLine('P 16 202 1037'); feedLine('O 1 1 392 398 13203 12973 0 11072');`);
  assert.equal(run("st.stopPoint.pose.y"), 0.198);
  run("feedLine('N 2 1 0 400 0 1'); feedLine('O 1 0 594 0 13009 -1 2 11072');");
  assert.equal(run("st.stopPoint.pose.y"), 0.198);
  run(`feedLine('N 2 7 0 400 0 1'); feedLine('P 16 258 1037');
       feedLine('O 1 1 392 398 13203 12973 0 11072');`);
  assert.equal(run("st.stopPoint.pose.y"), 0.258);
  run("feedLine('N 3 0 0 0 0 0');");
  assert.equal(run("st.stopPoint"), null);
});

test("front alignment changes clear projected points and grid while preserving navigation", () => {
  const { run } = dashboard();
  run("feedLine('N 2 1 0 1400 2 14'); feedLine('W 2 0 0 100');feedLine('P 0 200 900');");
  const seed = "st.pts=[{x:3,y:4,t:100}];st.grid.set('3,4',2);st.prevPose={x:3,y:4,th:5};";
  run(seed + "feedLine('O 1 0 1000 0 11072 -1 1 11072');");
  assert.equal(run("st.pts.length"), 0);
  assert.equal(run("st.grid.size"), 0);
  assert.equal(run("st.prevPose"), null);
  assert.equal(run("st.pose.y"), 0.2);
  assert.equal(run("st.nav.run"), 2);
  assert.equal(run("st.waypoints.size"), 1);
  assert.equal(run("st.trail.length"), 1);
  run(seed + "feedLine('O 1 0 1000 0 11072 -1 1 11072');");
  assert.equal(run("st.pts.length"), 1);
  assert.equal(run("st.grid.size"), 1);
  run("feedLine('O 1 0 1000 0 11072 -1 1 11136');");
  assert.equal(run("st.pts.length"), 0);
  assert.equal(run("st.grid.size"), 0);
  run(seed + "feedLine('O 1 0 1000 0 11072 -1 1 -1');");
  assert.equal(run("st.pts.length"), 0);
  assert.equal(run("st.grid.size"), 0);
});

test("downloaded CSV maps every diagnostic and control value under its actual header", async () => {
  const { run, downloads } = dashboard();
  run("document.getElementById('btnRec').click();");
  run("feedLine('N 17 1 0 1400 2 14');");
  run("feedLine('P 124 -211 903');");
  run("feedLine('T imu 102 10002 207');");
  run("feedLine('D 11 12 13 14 15 16 17');");
  run("feedLine('A 17 1 6 1 -123 456 -321 654');");
  run("feedLine('O 1 0 344 247 11072 11520 2 11072');");
  run("feedLine('C 17 141 162 133 157 903 899 -123 1');");
  run("feedLine('F 1 2 3 4 5 6 7 8 1 10 10001 12');");
  run("recordRow('command', [...Array(CSV_TASK_OFFSET).fill(''), 'GOTO 0 1.4']);");
  run("document.getElementById('btnRec').click();");
  assert.equal(downloads.length, 1);
  const [header, ...lines] = (await downloads[0].text()).trimEnd().split("\n").map(line => line.split(","));
  assert.equal(header.length, 83);
  assert.equal(new Set(header).size, header.length);
  const rows = lines.map(values => {
    assert.equal(values.length, header.length);
    return Object.fromEntries(header.map((field, index) => [field, values[index]]));
  });
  const byKind = kind => rows.find(row => row.kind === kind);
  const selected = (kind, keys) => Object.fromEntries(keys.map(key => [key, byKind(kind)[key]]));
  assert.deepEqual(selected("timing", ["total", "task_or_command", "count", "period_us", "max_us", "lidar_drop"]),
    { total: "", task_or_command: "imu", count: "102", period_us: "10002", max_us: "207", lidar_drop: "" });
  assert.deepEqual(selected("diagnostics", ["max_us", "lidar_drop", "cmd_drop", "path_drop", "imu_sem_full",
      "imu_errors", "i2c_wait_max_us", "rx_drop", "drive_enabled"]), {
    max_us: "", lidar_drop: "11", cmd_drop: "12", path_drop: "13", imu_sem_full: "14",
    imu_errors: "15", i2c_wait_max_us: "16", rx_drop: "17", drive_enabled: "",
  });
  assert.deepEqual(selected("drive", ["run", "rx_drop", "drive_enabled", "fault_code", "imu_ready", "left_ticks",
      "right_ticks", "left_pwm", "right_pwm", "lidar_fresh"]), {
    run: "17", rx_drop: "", drive_enabled: "1", fault_code: "6", imu_ready: "1",
    left_ticks: "-123", right_ticks: "456", left_pwm: "-321", right_pwm: "654", lidar_fresh: "",
  });
  assert.deepEqual(selected("control", ["run", "front_q6", "left_ref_mm_s", "right_ref_mm_s", "left_actual_mm_s",
      "right_actual_mm_s", "gyro_yaw10", "fused_yaw10", "bias_mdps", "brake_active"]), {
    run: "17", front_q6: "", left_ref_mm_s: "141", right_ref_mm_s: "162", left_actual_mm_s: "133",
    right_actual_mm_s: "157", gyro_yaw10: "903", fused_yaw10: "899", bias_mdps: "-123", brake_active: "1",
  });
  assert.deepEqual(selected("obstacle", ["run", "right_pwm", "lidar_fresh", "lidar_blocked", "nearest_mm",
      "stop_mm", "nearest_q6", "stop_q6", "motion", "front_q6", "left_ref_mm_s"]), {
    run: "17", right_pwm: "", lidar_fresh: "1", lidar_blocked: "0", nearest_mm: "344",
    stop_mm: "247", nearest_q6: "11072", stop_q6: "11520", motion: "2", front_q6: "11072", left_ref_mm_s: "",
  });
  assert.deepEqual(selected("i2c", ["imu_nack", "imu_timeout", "imu_bus_busy", "imu_other_error",
      "oled_nack", "oled_timeout", "oled_bus_busy", "oled_other_error", "oled_paused",
      "oled_chunks_sent", "imu_sample_gap_max_us", "imu_bus_recoveries"]), {
    imu_nack: "1", imu_timeout: "2", imu_bus_busy: "3", imu_other_error: "4",
    oled_nack: "5", oled_timeout: "6", oled_bus_busy: "7", oled_other_error: "8",
    oled_paused: "1", oled_chunks_sent: "10", imu_sample_gap_max_us: "10001", imu_bus_recoveries: "12",
  });
  assert.equal(byKind("command").total, "");
  assert.equal(byKind("command").task_or_command, "GOTO 0 1.4");
  assert.equal(byKind("nav").total, "14");
  assert.equal(byKind("pose").x_m, "0.124");
  assert.equal(byKind("i2c").oled_write_enabled, "");
});

test("I2C telemetry keeps OLED failures distinct and renders its paused state", () => {
  const { run, text } = dashboard();
  run("feedLine('A 17 1 0 1 50 50 0 0'); feedLine('I 2 2 3 0 0');");
  run("feedLine('F 1 0 2 0 4 5 0 0 1 42 10002 0');");
  assert.match(text("dDriveReadings"), /IMU 样本 2 ms · 读失败 3.*OLED 暂停 · 写失败 9/);
  run("feedLine('F 1 0 2 0 4 5 0 0 0 43 10002 0');");
  assert.match(text("dDriveReadings"), /OLED 已写 43 块 · 写失败 9/);
  assert.equal(parse("F 1 0 2 0 4 5 0 0 2 42 10002 0"), null);
  assert.equal(parse("F 1 0 2 0 4 5 0 0 1 42 10002 -1"), null);
});

test("OLED switch telemetry validates flags and keeps the board's event time and sample", () => {
  const legacy = "F 1 0 2 0 4 5 0 0 0 43 10002 0";
  assert.equal(parse(legacy).oledSwitch, undefined);
  assert.equal(parse(legacy + " 0 1 3 1200"), null);
  assert.equal(parse(legacy + " 2 1 3 1200 43"), null);
  assert.equal(parse(legacy + " 0 1 3 -100 43"), null);
  assert.deepEqual(parse(legacy + " 0 1 3 1200 43").oledSwitch,
    { enabled: 0, allowed: 1, count: 3, boardMs: 1200, chunksAtSwitch: 43 });
});

test("OLED switch is gated by standby and logs only confirmed state changes in CSV", async () => {
  const { run, text, downloads, setTime } = dashboard();
  const writes = await run(`(async () => {
    const writes = [];
    st.connected = true;
    btWrite = { properties: { writeWithoutResponse: true }, writeValueWithoutResponse: async bytes => {
      writes.push(String.fromCharCode(...bytes).trim());
    } };
    const button = document.getElementById('btnOledWrite');
    const sample = (chunks, enabled, allowed, count, ms, atSwitch) =>
      feedLine('F 0 0 0 0 0 0 0 0 0 ' + chunks + ' 10000 0 ' +
               [enabled, allowed, count, ms, atSwitch].join(' '));
    feedLine('N 0 0 0 0 0 0');
    feedLine('A 0 1 0 1 0 0 0 0');
    await button.onclick(); // No supported firmware status yet.
    sample(45, 1, 0, 0, 0, 0);
    await button.onclick(); // Firmware veto despite zero PWM.
    sample(45, 1, 1, 0, 0, 0);
    feedLine('A 0 1 0 1 0 0 50 0');
    await button.onclick(); // Previous permission is stale relative to the PWM.
    feedLine('A 0 1 0 1 0 0 0 0');
    document.getElementById('btnRec').click();
    await button.onclick();
    await button.onclick(); // Duplicate click while waiting for the board.
    sample(46, 0, 1, 1, 1200, 46);
    sample(46, 0, 1, 1, 1200, 46);
    await button.onclick();
    sample(49, 1, 1, 2, 3700, 46);
    document.getElementById('btnRec').click();
    return writes;
  })()`);
  assert.deepEqual(Array.from(writes), ["OLED 0", "OLED 1"]);
  assert.equal(text("btnOledWrite"), "关闭 OLED 写入");
  setTime(3200);
  assert.equal(run("updateOledControl(); document.getElementById('btnOledWrite').disabled;"), true);
  const [header, ...lines] = (await downloads[0].text()).split("\n").map(line => line.split(","));
  const rows = lines.map(values => Object.fromEntries(header.map((field, index) => [field, values[index]])));
  assert.deepEqual(rows.filter(row => row.kind === "oled_switch").map(row => [
    row.oled_write_enabled, row.oled_switch_count, row.oled_switch_board_ms,
    row.oled_chunks_at_switch, row.oled_chunks_sent,
  ]), [["0", "1", "1200", "46", "46"], ["1", "2", "3700", "46", "49"]]);
});

test("a hit snaps along the wall the beam is facing", () => {
  const { snapToMazeBorder } = require("./part2_protocol.js");
  const horizontal = snapToMazeBorder({ x: 0.04, y: 1.02 }, { x: 0.1, y: 1 });
  assert.equal(horizontal.x, 0.04);
  assert.ok(Math.abs(horizontal.y - 1.0155) < 1e-9);
  const vertical = snapToMazeBorder({ x: 1.20, y: 0.32 }, { x: 1, y: 0.2 });
  assert.ok(Math.abs(vertical.x - 1.0155) < 1e-9);
  assert.equal(vertical.y, 0.32);
  const crossing = snapToMazeBorder({ x: 1.20, y: 0.32 }, { x: 0.2, y: 1 });
  assert.equal(crossing.x, 1.20);
  assert.ok(Math.abs(crossing.y - 0.3385) < 1e-9);
  const offset = snapToMazeBorder({ x: 1.30, y: 0.10 }, { x: 1, y: 0 });
  assert.ok(Math.abs(offset.x - 1.0155) < 1e-9);
  assert.equal(offset.y, 0.10);
});
