"use strict";

// The robot's text protocol crosses BLE notification boundaries.
const Part2Protocol = (() => {
  const timingTasks = ["imu", "lidar", "rx", "plan", "pose", "track", "motor", "oled", "tx"];
  const diagnosticFields = ["lidar_drop", "cmd_drop", "path_drop", "imu_sem_full",
                            "imu_errors", "i2c_wait_max_us", "rx_drop"];
  const oledSwitchFields = ["oled_write_enabled", "oled_switch_allowed", "oled_switch_count",
                            "oled_switch_board_ms", "oled_chunks_at_switch"];
  const i2cFields = ["imu_nack", "imu_timeout", "imu_bus_busy", "imu_other_error",
                     "oled_nack", "oled_timeout", "oled_bus_busy", "oled_other_error",
                     "oled_paused", "oled_chunks_sent", "imu_sample_gap_max_us", "imu_bus_recoveries",
                     ...oledSwitchFields];
  const driveFields = ["drive_enabled", "fault_code", "imu_ready", "left_ticks", "right_ticks",
                       "left_pwm", "right_pwm"];
  const obstacleFields = ["lidar_fresh", "lidar_blocked", "nearest_mm", "stop_mm",
                          "nearest_q6", "stop_q6", "motion", "front_q6"];
  const controlFields = ["left_ref_mm_s", "right_ref_mm_s", "left_actual_mm_s", "right_actual_mm_s",
                         "gyro_yaw10", "fused_yaw10", "bias_mdps", "brake_active"];
  const planFields = ["plan_board_ms", "plan_scans", "plan_current_x", "plan_current_y",
                      "plan_next_x", "plan_next_y", "plan_wall_confirmed", "plan_reason"];
  const stackFields = ["stack_board_ms", "plan_stack_min_free_bytes", "plan_stack_total_bytes",
                       "reset_flags", "previous_stack_overflow_task"];
  const speedFields = ["speed_board_ms", "ot1_mv", "ot2_mv", "auto_straight_mm_s",
                       "auto_pivot_deg_s", "pivot_yaw_fixes", "pivot_yaw_sum_mdeg"];
  const lidarFullTurnQ6 = 360 * 64;
  const lidarMotions = ["停止或方向未报", "前进", "倒车", "原地左转", "原地右转"];
  const lidarStopState = 7;
  const lidarStops = {
    8: { title: "近处障碍停车", hint: "清除车身周围的障碍物，确认路线安全后重新发送行驶指令。" },
    9: { title: "LiDAR 数据过期停车", hint: "检查雷达供电、接线和点云，数据恢复后重新发送行驶指令。" },
    10: { title: "行驶方向缺少雷达回波", hint: "检查扫描平面、遮挡和该方向的点云。" },
  };
  const integer = /^-?\d+$/;
  const decimal = /^[+-]?(?:\d+(?:\.\d*)?|\.\d+)$/;
  const mazeSize = 5;
  const mazeCellMm = 677;
  const originHeadings = [0, 90, 180, 270];
  const validMazeCell = (x, y) => [x, y].every(value => Number.isInteger(value) && value >= 0 && value < mazeSize);

  function integers(tokens, expected) {
    if (tokens.length !== expected || tokens.some(t => !integer.test(t))) return null;
    const values = tokens.map(Number);
    return values.every(Number.isSafeInteger) ? values : null;
  }

  function parse(line) {
    const [kind, ...tokens] = line.trim().split(/\s+/);
    if (kind === "N") {
      const n = integers(tokens, 6);
      if (!n) return null;
      const [run, state, x, y, index, total] = n;
      if (run < 0 || state < 0 || state > lidarStopState || index < 0 || index > total || total > 255) return null;
      return { kind, run, state, x: x / 1000, y: y / 1000, index, total };
    }
    if (kind === "W") {
      const n = integers(tokens, 4);
      if (!n) return null;
      const [run, index, x, y] = n;
      if (run < 0 || index < 0 || index >= 255) return null;
      return { kind, run, index, x: x / 1000, y: y / 1000 };
    }
    if (kind === "V") {
      const n = integers(tokens, 2);
      if (!n || n.some(value => value < 0)) return null;
      const [run, revision] = n;
      return { kind, run, revision };
    }
    if (kind === "J") {
      const n = integers(tokens, 4);
      if (!n) return null;
      const [revision, xCell, yCell, heading] = n;
      if (revision === 0 && xCell === -1 && yCell === -1 && heading === -1) {
        return { kind, revision };
      }
      if (revision <= 0 || revision > 0xffffffff || !validMazeCell(xCell, yCell) ||
          !originHeadings.includes(heading)) return null;
      return { kind, revision, xCell, yCell, heading };
    }
    if (kind === "M") {
      const n = integers(tokens, tokens.length === 15 ? 15 : 13);
      if (!n) return null;
      const [state, reason, roundTrip, route, x, y, exitMs, returnMs,
             scans, matches, shiftMm, turnMdeg, residualMm, homeX, homeY] = n;
      if (state < 0 || state > 8 || reason < 0 || reason > 9 ||
          ![0, 1].includes(roundTrip) || route < 0 || route > 2 ||
          [exitMs, returnMs, scans, matches, shiftMm, residualMm].some(value => value < 0)) return null;
      const result = { kind, state, reason, roundTrip, route, exitX: x / 1000, exitY: y / 1000,
                       exitMs, returnMs, scans, matches, shiftMm, turnMdeg, residualMm };
      return homeX === undefined ? result : { ...result, homeX: homeX / 1000, homeY: homeY / 1000 };
    }
    if (kind === "G") {
      const n = integers(tokens.slice(0, 4), 4);
      if (!n || tokens.length !== 5) return null;
      const [size, originMm, cellMm, row] = n;
      const cells = tokens[4];
      if (size < 1 || size > 256 || cellMm < 1 || cellMm > 1000 ||
          row < 0 || row >= size || cells.length !== size || !/^[012]+$/.test(cells)) return null;
      return { kind, size, originMm, cellMm, row, cells };
    }
    if (kind === "H") {
      const n = integers(tokens, 9);
      if (!n) return null;
      const [frontMm, rearMm, halfWidthMm, clearanceMm, lidarForwardMm, lidarRightMm,
             nearMm, corridorLengthMm, corridorHalfWidthMm] = n;
      const dimensions = [frontMm, rearMm, halfWidthMm, clearanceMm, nearMm, corridorLengthMm, corridorHalfWidthMm];
      if (dimensions.some(mm => mm <= 0 || mm > 3000) ||
          Math.abs(lidarForwardMm) > 3000 || Math.abs(lidarRightMm) > 3000) return null;
      return { kind, frontMm, rearMm, halfWidthMm, clearanceMm, lidarForwardMm, lidarRightMm,
               nearMm, corridorLengthMm, corridorHalfWidthMm };
    }
    if (kind === "Q") {
      const n = integers(tokens, speedFields.length);
      if (!n || n.slice(0, 6).some(v => v < 0 || v > 0xffffffff) ||
          n[1] > 3300 || n[2] > 3300 || n[3] < 120 || n[3] > 300 ||
          n[4] < 60 || n[4] > 85 || Math.abs(n[6]) > 0x7fffffff) return null;
      return { kind, values: n };
    }
    if (kind === "U") {
      const n = integers(tokens, stackFields.length);
      if (!n || n.some(v => v < 0) || n[0] > 0xffffffff || n[1] > n[2] || n[2] === 0 ||
          n[2] > 131072 || n[3] > 255 || n[4] > 8) return null;
      return { kind, values: n };
    }
    if (kind === "K") {
      const n = integers(tokens.slice(0, 6), 6);
      const reason = tokens[6];
      if (!n || tokens.length !== 7 || !/^[a-z_]{1,32}$/.test(reason)) return null;
      const [run, boardMs, scans, current, next, wall] = n;
      if ([run, boardMs, scans].some(value => value < 0 || value > 0xffffffff) ||
          current < 0 || current >= mazeSize * mazeSize ||
          next < -1 || next >= mazeSize * mazeSize ||
          !(next === -1 || next === current ? wall === -1 : wall === 0 || wall === 1)) return null;
      return { kind, run, boardMs, scans, current, next, wall, reason };
    }
    if (kind === "T") {
      const [task, ...args] = tokens;
      const n = integers(args, 3);
      if (!timingTasks.includes(task) || !n || n.some(value => value < 0)) return null;
      const [count, periodUs, maxUs] = n;
      return { kind, task, count, periodUs, maxUs };
    }
    if (kind === "D") {
      const n = integers(tokens, diagnosticFields.length);
      if (!n || n.some(value => value < 0)) return null;
      return { kind, values: n };
    }
    if (kind === "I") {
      const n = integers(tokens, 5);
      if (!n) return null;
      const [state, ageMs, errors, mutexMisses, recoveries] = n;
      if (state < 0 || state > 2 || ageMs < -1 || [errors, mutexMisses, recoveries].some(value => value < 0)) return null;
      return { kind, state, ageMs, errors, mutexMisses, recoveries };
    }
    if (kind === "F") {
      const legacyLength = i2cFields.length - oledSwitchFields.length;
      const values = integers(tokens, legacyLength) ?? integers(tokens, i2cFields.length);
      if (!values || values.some(value => value < 0 || value > 0xffffffff) ||
          ![0, 1].includes(values[8])) return null;
      if (values.length === legacyLength) return { kind, values };
      const [enabled, allowed, count, boardMs, chunksAtSwitch] = values.slice(legacyLength);
      if (![enabled, allowed].every(value => value === 0 || value === 1)) return null;
      return { kind, values, oledSwitch: { enabled, allowed, count, boardMs, chunksAtSwitch } };
    }
    if (kind === "A") {
      const n = integers(tokens, 8);
      if (!n) return null;
      const [run, drive, fault, imuReady, leftTicks, rightTicks, leftPwm, rightPwm] = n;
      if (run < 0 || ![0, 1].includes(drive) || fault < 0 || fault > 255 ||
          ![0, 1].includes(imuReady)) return null;
      return { kind, run, drive, fault, imuReady, leftTicks, rightTicks, leftPwm, rightPwm };
    }
    if (kind === "O") {
      const extended = tokens.length === obstacleFields.length;
      const n = integers(tokens, extended ? obstacleFields.length : 4);
      if (!n) return null;
      const [fresh, blocked, nearestMm, stopMm] = n;
      if (![0, 1].includes(fresh) || ![0, 1].includes(blocked) || nearestMm < 0 || stopMm < 0) return null;
      const result = { kind, fresh, blocked, nearestMm, stopMm };
      if (!extended) return result;
      const [nearestQ6, stopQ6, motion, frontQ6] = n.slice(4);
      if ([nearestQ6, stopQ6, frontQ6].some(angle => angle < -1 || angle >= lidarFullTurnQ6) ||
          motion < 0 || motion >= lidarMotions.length) return null;
      return { ...result, nearestQ6, stopQ6, motion, frontQ6 };
    }
    if (kind === "C") {
      const n = integers(tokens, 9);
      if (!n) return null;
      const [run, leftRef, rightRef, leftActual, rightActual, gyroYaw10, fusedYaw10, biasMdps, brake] = n;
      if (run < 0 || ![0, 1].includes(brake)) return null;
      return { kind, run, leftRef, rightRef, leftActual, rightActual, gyroYaw10, fusedYaw10, biasMdps, brake };
    }
    return null;
  }

  function relativeBearingQ6(rawQ6, frontQ6) {
    if (!(rawQ6 >= 0 && frontQ6 >= 0)) return null;
    return (rawQ6 - frontQ6 + lidarFullTurnQ6) % lidarFullTurnQ6;
  }

  function coordinateCommand(kind, limit, xText, yText) {
    const coordinates = [xText.trim(), yText.trim()];
    if (!coordinates.every(value => decimal.test(value))) throw new Error("请输入两个十进制坐标，单位为米。");
    const numbers = coordinates.map(Number);
    if (!numbers.every(value => Math.abs(value) <= limit)) throw new Error(`坐标超出 ±${limit} m。`);
    const [x, y] = numbers.map(value => Number(value.toFixed(3)));
    return `${kind} ${x} ${y}\r\n`;
  }

  const targetCommand = (x, y) => coordinateCommand("GOTO", 3, x, y);
  const exitCommand = (x, y) => coordinateCommand("EXIT", 3.5, x, y);

  function mazeCoordinates(xText, yText) {
    const coordinate = integers([xText.trim(), yText.trim()], 2);
    if (!coordinate || !validMazeCell(...coordinate)) throw new Error("格坐标须为 0 到 4 的整数。");
    return coordinate;
  }

  function originCommand(xText, yText, headingText) {
    const [x, y] = mazeCoordinates(xText, yText);
    const heading = integers([headingText.trim()], 1)?.[0];
    if (!originHeadings.includes(heading)) throw new Error("请选择小车当前的车头朝向。");
    return `ORIGIN ${x} ${y} ${heading}\r\n`;
  }

  function mazePosition(xCell, yCell) {
    return { x: xCell * mazeCellMm / 1000, y: yCell * mazeCellMm / 1000 };
  }

  /* Snap onto the nearest cell border along the axis the beam faces. */
  function snapToMazeBorder(point, direction) {
    const cell = mazeCellMm / 1000;
    const limit = cell / 2;
    const border = value => (Math.floor(value / cell) + 0.5) * cell;
    const horizontal = Math.abs(direction?.y || 0) > Math.abs(direction?.x || 0);
    if (horizontal) {
      const line = border(point.y);
      return { x: point.x, y: Math.abs(point.y - line) <= limit ? line : point.y };
    }
    const line = border(point.x);
    return { x: Math.abs(point.x - line) <= limit ? line : point.x, y: point.y };
  }

  function mazeExitCommand(xText, yText) {
    const { x, y } = mazePosition(...mazeCoordinates(xText, yText));
    return exitCommand(String(x), String(y));
  }

  function lineReceiver(receive) {
    let buffer = "";
    let overflow = false;
    return chunk => {
      for (const char of chunk) {
        if (char === "\r" || char === "\n") {
          if (buffer && !overflow) receive(buffer);
          buffer = "";
          overflow = false;
        } else if (!overflow) {
          buffer += char;
          if (buffer.length > 512) {
            buffer = "";
            overflow = true;
          }
        }
      }
    };
  }

  return { timingTasks, diagnosticFields, driveFields, obstacleFields, controlFields, i2cFields, planFields, stackFields, speedFields,
           lidarStopState, lidarStops, lidarMotions, relativeBearingQ6, parse, targetCommand, exitCommand, lineReceiver,
           mazeSize, mazeCellMm, validMazeCell, mazeCoordinates, mazePosition, snapToMazeBorder,
           originCommand, mazeExitCommand };
})();

if (typeof module === "object") module.exports = Part2Protocol;
