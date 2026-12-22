/* All flight logic lives here. The local server and drone relay only transport messages. */

const COPTER_MODES = {
  STABILIZE: 0, ACRO: 1, ALT_HOLD: 2, AUTO: 3, GUIDED: 4, LOITER: 5, RTL: 6,
  CIRCLE: 7, LAND: 9, DRIFT: 11, SPORT: 13, POSHOLD: 16, BRAKE: 17,
  GUIDED_NOGPS: 20, SMART_RTL: 21, FLOWHOLD: 22,
};
const MODE_NAMES = Object.fromEntries(Object.entries(COPTER_MODES).map(([k, v]) => [v, k]));

const MAV = {
  CMD_NAV_WAYPOINT: 16,
  CMD_NAV_LOITER_UNLIM: 17,
  CMD_NAV_RETURN_TO_LAUNCH: 20,
  CMD_NAV_LAND: 21,
  CMD_NAV_TAKEOFF: 22,
  CMD_DO_SET_MODE: 176,
  CMD_DO_SET_HOME: 179,
  CMD_DO_REPOSITION: 192,
  CMD_COMPONENT_ARM_DISARM: 400,
  CMD_MISSION_START: 300,
  CMD_CONDITION_YAW: 115,
  CMD_DO_CHANGE_SPEED: 178,
  CMD_PREFLIGHT_REBOOT_SHUTDOWN: 246,
  CMD_GET_HOME_POSITION: 410,
  CMD_SET_MESSAGE_INTERVAL: 511,
  CMD_REQUEST_MESSAGE: 512,
  FRAME_GLOBAL_RELATIVE_ALT: 6,
  FRAME_GLOBAL_RELATIVE_ALT_INT: 6,
  FRAME_LOCAL_NED: 1,
  FRAME_BODY_NED: 8,
  PARAM_REAL32: 9,
};

const MSG_INTERVALS = [
  [0, 1],     // HEARTBEAT already 1 Hz from FC, still request
  [1, 2],     // SYS_STATUS
  [24, 4],    // GPS_RAW_INT
  [30, 10],   // ATTITUDE
  [33, 5],    // GLOBAL_POSITION_INT
  [32, 5],    // LOCAL_POSITION_NED
  [74, 4],    // VFR_HUD
  [242, 1],   // HOME_POSITION
  [49, 1],    // GPS_GLOBAL_ORIGIN
  [193, 2],   // EKF_STATUS_REPORT
  [42, 2],    // MISSION_CURRENT
];

const MAP_SPAN_M = 4;
const CMS_PER_MS = 100;

function cmsToMs(cms) {
  return cms / CMS_PER_MS;
}

function msToCms(ms) {
  return ms * CMS_PER_MS;
}

let velocityTimer = null;

const state = {
  ws: null,
  targetSystem: 1,
  targetComponent: 1,
  connected: false,
  lastHb: 0,
  armed: false,
  mode: null,
  lat: null, lon: null, altRel: 0, altAmsl: 0,
  north: 0, east: 0,
  vn: 0, ve: 0, vd: 0,
  roll: 0, pitch: 0, yaw: 0,
  heading: 0, gs: 0, vs: 0,
  batteryV: null, batteryPct: null,
  gpsFix: 0, sats: 0,
  homeLat: null, homeLon: null,
  ekf: null,
  missionSeq: 0,
  params: {},
  mission: [],
  uploadWaitSeq: null,
  downloadExpected: 0,
  downloadGot: {},
  velocity: { vx: 0, vy: 0, vz: 0, frame: 8, active: false, until: 0 },
  lastFcText: "",
  lastFcAt: 0,
  missionSeededFromGps: false,
  trail: [],
};

const CMD_NAMES = {
  16: "Waypoint",
  17: "Loiter",
  20: "RTL",
  21: "Land",
  22: "Takeoff",
  115: "Yaw",
  176: "Set mode",
  178: "Set speed",
  179: "Set home",
  192: "Reposition",
  246: "Reboot",
  300: "Start mission",
  400: "Arm/disarm",
  410: "Get home",
  511: "Message interval",
  512: "Request message",
};

const RESULT_NAMES = {
  0: "accepted",
  1: "temporarily rejected",
  2: "denied",
  3: "unsupported",
  4: "failed",
  5: "in progress",
  6: "cancelled",
};

const SPEED_MODES = new Set([
  COPTER_MODES.GUIDED, COPTER_MODES.AUTO, COPTER_MODES.RTL, COPTER_MODES.FOLLOW,
].filter((v) => v !== undefined));
// FOLLOW is 23 in ArduCopter; keep it even if it is not in the mode dropdown.
SPEED_MODES.add(23);

// Copter refuses GCS arming in LAND, RTL, CIRCLE, BRAKE, SMART_RTL, and a few others.
const ARMABLE_MODES = new Set([
  COPTER_MODES.STABILIZE, COPTER_MODES.ACRO, COPTER_MODES.ALT_HOLD,
  COPTER_MODES.GUIDED, COPTER_MODES.LOITER, COPTER_MODES.DRIFT,
  COPTER_MODES.SPORT, COPTER_MODES.POSHOLD, COPTER_MODES.GUIDED_NOGPS,
  COPTER_MODES.FLOWHOLD,
]);

function showError(text) {
  const banner = $("alertBanner");
  banner.textContent = text;
  banner.classList.remove("hidden");
  log(`ERROR: ${text}`);
}

function clearError() {
  $("alertBanner").classList.add("hidden");
}

function modeName() {
  return MODE_NAMES[state.mode] || String(state.mode ?? "unknown");
}

function recentFcText() {
  if (!state.lastFcText || Date.now() - state.lastFcAt > 4000) return "";
  return ` Vehicle said: ${state.lastFcText}`;
}

function explainFailure(command, result) {
  const name = CMD_NAMES[command] || `Command ${command}`;
  const resultText = RESULT_NAMES[result] || `result ${result}`;
  let hint = "";
  if (command === MAV.CMD_DO_SET_MODE) {
    hint = " GUIDED needs a position estimate. Wait until GPS is locked and the vehicle reports it is using GPS, then set GUIDED again.";
  } else if (command === MAV.CMD_NAV_TAKEOFF) {
    hint = state.altRel >= 1
      ? " The vehicle is already in the air. Click the map to move."
      : " Takeoff needs the vehicle armed and in GUIDED.";
  } else if (command === MAV.CMD_DO_CHANGE_SPEED) {
    hint = ` Current mode is ${modeName()}. Set speed works only in GUIDED, AUTO, RTL, or FOLLOW.`;
  } else if (command === MAV.CMD_COMPONENT_ARM_DISARM) {
    hint = ` Current mode is ${modeName()}. LAND, RTL, CIRCLE, BRAKE, and SMART_RTL cannot arm. Switch to GUIDED or STABILIZE first, and wait for GPS if the vehicle is still initializing.`;
  } else if (command === MAV.CMD_CONDITION_YAW) {
    hint = " Yaw needs a mode that accepts a heading command, usually GUIDED.";
  }
  return `${name} ${resultText}.${hint}${recentFcText()}`;
}

const $ = (id) => document.getElementById(id);
const logEl = $("log");

function log(line) {
  const t = new Date().toLocaleTimeString();
  logEl.textContent = `[${t}] ${line}\n` + logEl.textContent;
}

function send(msg, fields) {
  if (!state.ws || state.ws.readyState !== WebSocket.OPEN) return;
  state.ws.send(JSON.stringify({ type: "send", msg, fields }));
}

function cmdLong(command, params = {}) {
  send("COMMAND_LONG", {
    target_system: state.targetSystem,
    target_component: state.targetComponent,
    command,
    confirmation: 0,
    param1: params.p1 ?? 0,
    param2: params.p2 ?? 0,
    param3: params.p3 ?? 0,
    param4: params.p4 ?? 0,
    param5: params.p5 ?? 0,
    param6: params.p6 ?? 0,
    param7: params.p7 ?? 0,
  });
}

function heartbeat() {
  send("HEARTBEAT", {
    type: 6,
    autopilot: 8,
    base_mode: 0,
    custom_mode: 0,
    system_status: 4,
    mavlink_version: 3,
  });
}

function requestStreams() {
  send("REQUEST_DATA_STREAM", {
    target_system: state.targetSystem,
    target_component: state.targetComponent,
    req_stream_id: 0,
    req_message_rate: 4,
    start_stop: 1,
  });
  for (const [id, hz] of MSG_INTERVALS) {
    cmdLong(MAV.CMD_SET_MESSAGE_INTERVAL, { p1: id, p2: Math.round(1e6 / hz) });
  }
  requestHome();
}

function requestHome() {
  cmdLong(MAV.CMD_GET_HOME_POSITION);
  cmdLong(MAV.CMD_REQUEST_MESSAGE, { p1: 242 });
  cmdLong(MAV.CMD_REQUEST_MESSAGE, { p1: 49 });
}

function setMode(name) {
  const mode = COPTER_MODES[name];
  if (mode === undefined) return;
  clearError();
  cmdLong(MAV.CMD_DO_SET_MODE, { p1: 1, p2: mode });
  log(`Set mode ${name}`);
}

function sendArm(force = false) {
  cmdLong(MAV.CMD_COMPONENT_ARM_DISARM, { p1: 1, p2: force ? 21196 : 0 });
  log("Arm requested");
}

function arm(force = false) {
  if (state.armed) {
    showError(state.altRel >= 1
      ? "Already armed and in the air. Click the map to move."
      : "Already armed. Click Takeoff, then click the map.");
    return;
  }
  if (!confirm("Arm the vehicle? Propellers must be clear.")) return;
  clearError();
  if (ARMABLE_MODES.has(state.mode)) {
    sendArm(force);
    return;
  }
  const nextMode = state.gpsFix >= 3 ? "GUIDED" : "STABILIZE";
  log(`Arm: ${modeName()} is not armable, switching to ${nextMode}`);
  setMode(nextMode);
  const started = Date.now();
  const waitArmable = () => {
    if (ARMABLE_MODES.has(state.mode)) {
      sendArm(force);
      return;
    }
    if (Date.now() - started > 2500) {
      showError(`Arm refused: ${modeName()} mode is not armable. Switch to GUIDED or STABILIZE first.`);
      return;
    }
    setTimeout(waitArmable, 150);
  };
  setTimeout(waitArmable, 150);
}

function disarm(force = false) {
  if (state.altRel > 0.5 && !force) {
    if (!confirm("Vehicle looks airborne. Disarm anyway?")) return;
    force = true;
  }
  cmdLong(MAV.CMD_COMPONENT_ARM_DISARM, { p1: 0, p2: force ? 21196 : 0 });
  log("Disarm requested");
}

function takeoff() {
  const alt = Number($("takeoffAlt").value);
  if (!state.armed) {
    showError("Takeoff refused: arm the vehicle first.");
    return;
  }
  if (state.altRel >= 1) {
    showError("Takeoff refused: already in the air. Click the map to move.");
    return;
  }
  if (state.gpsFix < 3 || state.lat == null) {
    showError("Takeoff refused: wait until GPS has a 3D fix.");
    return;
  }
  if (!(alt > 0)) {
    showError("Takeoff refused: altitude must be greater than 0.");
    return;
  }
  if (!confirm(`GUIDED takeoff to ${alt} m?`)) return;
  clearError();
  setMode("GUIDED");
  const started = Date.now();
  const waitGuided = () => {
    if (state.mode === COPTER_MODES.GUIDED) {
      cmdLong(MAV.CMD_NAV_TAKEOFF, { p7: alt });
      log(`Takeoff ${alt} m`);
      return;
    }
    if (Date.now() - started > 2500) {
      showError(`Takeoff not sent: mode is still ${modeName()}. Wait for GPS, set GUIDED, then take off.`);
      return;
    }
    setTimeout(waitGuided, 150);
  };
  setTimeout(waitGuided, 150);
}

function guidedGoto(lat, lon, alt) {
  if (!state.armed) {
    showError("Map move refused: arm, set GUIDED, and take off first.");
    return;
  }
  if (state.altRel < 1) {
    showError("Map move refused: take off first, then click the map.");
    return;
  }
  if (state.lat == null || state.lon == null || state.gpsFix < 3) {
    showError("Map move refused: wait until GPS has a 3D fix.");
    return;
  }
  if (state.mode !== COPTER_MODES.GUIDED) setMode("GUIDED");
  stopVelocityStream();
  send("SET_POSITION_TARGET_GLOBAL_INT", {
    time_boot_ms: 0,
    target_system: state.targetSystem,
    target_component: state.targetComponent,
    coordinate_frame: MAV.FRAME_GLOBAL_RELATIVE_ALT_INT,
    type_mask: 0b0000111111111000,
    lat_int: Math.round(lat * 1e7),
    lon_int: Math.round(lon * 1e7),
    alt,
    vx: 0, vy: 0, vz: 0, afx: 0, afy: 0, afz: 0, yaw: 0, yaw_rate: 0,
  });
  log(`Guided goto ${lat.toFixed(6)}, ${lon.toFixed(6)} alt ${alt.toFixed(1)}`);
}

function clearVelocityTimer() {
  if (velocityTimer != null) {
    clearTimeout(velocityTimer);
    velocityTimer = null;
  }
}

function stopVelocityStream() {
  clearVelocityTimer();
  if (!state.velocity.active) return;
  state.velocity.vx = 0;
  state.velocity.vy = 0;
  state.velocity.vz = 0;
  state.velocity.until = 0;
  sendVelocity();
  state.velocity.active = false;
}

function sendVelocity() {
  if (!state.velocity.active) return;
  if (state.velocity.until && Date.now() >= state.velocity.until) {
    stopVelocityStream();
    return;
  }
  if (!state.armed || state.altRel < 1) {
    clearVelocityTimer();
    state.velocity.active = false;
    state.velocity.until = 0;
    return;
  }
  send("SET_POSITION_TARGET_LOCAL_NED", {
    time_boot_ms: 0,
    target_system: state.targetSystem,
    target_component: state.targetComponent,
    coordinate_frame: state.velocity.frame || MAV.FRAME_BODY_NED,
    type_mask: 0b0000111111000111,
    x: 0, y: 0, z: 0,
    vx: state.velocity.vx, vy: state.velocity.vy, vz: state.velocity.vz,
    afx: 0, afy: 0, afz: 0, yaw: 0, yaw_rate: 0,
  });
}

function mapScale(cssW, cssH) {
  return Math.min(cssW, cssH) / MAP_SPAN_M;
}

function nedToBody(vn, ve, yaw) {
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  return {
    vx: vn * c + ve * s,
    vy: -vn * s + ve * c,
  };
}

function mapOrigin() {
  if (state.homeLat != null && state.homeLon != null) {
    return [state.homeLat, state.homeLon];
  }
  if (state.lat != null && state.lon != null) {
    const lat = state.lat - state.north / 111320;
    const lon = state.lon - state.east / (111320 * Math.cos(state.lat * Math.PI / 180));
    return [lat, lon];
  }
  return null;
}

function neToLatLon(north, east) {
  const origin = mapOrigin();
  if (!origin) return null;
  const [homeLat, homeLon] = origin;
  const lat = homeLat + north / 111320;
  const lon = homeLon + east / (111320 * Math.cos(homeLat * Math.PI / 180));
  return [lat, lon];
}

function latLonToNe(lat, lon) {
  const origin = mapOrigin();
  const homeLat = origin ? origin[0] : lat;
  const homeLon = origin ? origin[1] : lon;
  const north = (lat - homeLat) * 111320;
  const east = (lon - homeLon) * 111320 * Math.cos(homeLat * Math.PI / 180);
  return [north, east];
}

function defaultMission() {
  const origin = mapOrigin();
  const lat = origin ? origin[0] : (state.lat ?? 32.0853);
  const lon = origin ? origin[1] : (state.lon ?? 34.7818);
  if (origin) state.missionSeededFromGps = true;
  state.mission = [
    { command: MAV.CMD_NAV_TAKEOFF, lat, lon, alt: 5 },
    { command: MAV.CMD_NAV_WAYPOINT, lat: lat + 0.00015, lon, alt: 8 },
    { command: MAV.CMD_NAV_WAYPOINT, lat: lat + 0.00015, lon: lon + 0.00015, alt: 8 },
    { command: MAV.CMD_NAV_RETURN_TO_LAUNCH, lat: 0, lon: 0, alt: 0 },
  ];
  renderMission();
}

function renderMission() {
  const body = $("missionBody");
  body.innerHTML = "";
  state.mission.forEach((item, i) => {
    const tr = document.createElement("tr");
    tr.innerHTML = `
      <td>${i}</td>
      <td>
        <select data-i="${i}" data-k="command">
          <option value="${MAV.CMD_NAV_TAKEOFF}">TAKEOFF</option>
          <option value="${MAV.CMD_NAV_WAYPOINT}">WAYPOINT</option>
          <option value="${MAV.CMD_NAV_LAND}">LAND</option>
          <option value="${MAV.CMD_NAV_RETURN_TO_LAUNCH}">RTL</option>
        </select>
      </td>
      <td><input data-i="${i}" data-k="lat" value="${Number(item.lat).toFixed(7)}" /></td>
      <td><input data-i="${i}" data-k="lon" value="${Number(item.lon).toFixed(7)}" /></td>
      <td><input data-i="${i}" data-k="alt" value="${Number(item.alt).toFixed(1)}" /></td>
      <td><button data-del="${i}">✕</button></td>`;
    body.appendChild(tr);
    tr.querySelector("select").value = String(item.command);
  });
}

function missionItemFields(seq) {
  const item = state.mission[seq];
  return {
    target_system: state.targetSystem,
    target_component: state.targetComponent,
    seq,
    frame: MAV.FRAME_GLOBAL_RELATIVE_ALT,
    command: Number(item.command),
    current: seq === 0 ? 1 : 0,
    autocontinue: 1,
    param1: 0, param2: 0, param3: 0, param4: 0,
    x: Math.round(Number(item.lat) * 1e7),
    y: Math.round(Number(item.lon) * 1e7),
    z: Number(item.alt),
    mission_type: 0,
  };
}

function uploadMission() {
  if (!state.mission.length) {
    showError("Upload refused: mission is empty.");
    return;
  }
  clearError();
  send("MISSION_COUNT", {
    target_system: state.targetSystem,
    target_component: state.targetComponent,
    count: state.mission.length,
    mission_type: 0,
  });
  log(`Uploading ${state.mission.length} mission items`);
}

function downloadMission() {
  state.downloadExpected = 0;
  state.downloadGot = {};
  send("MISSION_REQUEST_LIST", {
    target_system: state.targetSystem,
    target_component: state.targetComponent,
    mission_type: 0,
  });
  log("Download mission");
}

function onMavlink(payload) {
  const f = payload.fields || {};
  if (payload.sysid && payload.sysid !== 255) {
    state.targetSystem = payload.sysid;
    state.targetComponent = payload.compid || 1;
  }
  switch (payload.msg) {
    case "HEARTBEAT":
      if (f.autopilot === 3 || f.type === 2) {
        state.connected = true;
        state.lastHb = Date.now();
        state.armed = Boolean(f.base_mode & 128);
        state.mode = f.custom_mode;
      }
      break;
    case "SYS_STATUS":
      state.batteryV = f.voltage_battery / 1000;
      state.batteryPct = f.battery_remaining;
      break;
    case "GPS_RAW_INT":
      state.gpsFix = f.fix_type;
      state.sats = f.satellites_visible;
      break;
    case "GLOBAL_POSITION_INT":
      state.lat = f.lat / 1e7;
      state.lon = f.lon / 1e7;
      state.altAmsl = f.alt / 1000;
      state.altRel = f.relative_alt / 1000;
      state.heading = f.hdg / 100;
      if (!state.missionSeededFromGps && state.gpsFix >= 3) defaultMission();
      break;
    case "LOCAL_POSITION_NED":
      state.north = f.x;
      state.east = f.y;
      state.vn = f.vx;
      state.ve = f.vy;
      state.vd = f.vz;
      recordTrail();
      break;
    case "ATTITUDE":
      state.roll = f.roll;
      state.pitch = f.pitch;
      state.yaw = f.yaw;
      break;
    case "VFR_HUD":
      state.gs = f.groundspeed;
      state.vs = f.climb;
      state.heading = f.heading;
      break;
    case "HOME_POSITION":
    case "GPS_GLOBAL_ORIGIN":
      if (payload.msg === "HOME_POSITION" || state.homeLat == null) {
        state.homeLat = f.latitude / 1e7;
        state.homeLon = f.longitude / 1e7;
        if (!state.missionSeededFromGps) defaultMission();
      }
      break;
    case "EKF_STATUS_REPORT":
      state.ekf = f.flags;
      break;
    case "MISSION_CURRENT":
      state.missionSeq = f.seq;
      break;
    case "STATUSTEXT":
      state.lastFcText = f.text;
      state.lastFcAt = Date.now();
      log(`FC: ${f.text}`);
      if ((f.severity ?? 6) <= 4 || /fail|denied|reject|error|armable|prearm/i.test(f.text || "")) showError(f.text);
      break;
    case "COMMAND_ACK":
      if (
        f.command === MAV.CMD_SET_MESSAGE_INTERVAL
        || f.command === MAV.CMD_GET_HOME_POSITION
        || f.command === MAV.CMD_REQUEST_MESSAGE
      ) break;
      if (f.result === 0 || f.result === 5) {
        log(`${CMD_NAMES[f.command] || `Command ${f.command}`} ${RESULT_NAMES[f.result] || f.result}`);
        if (f.result === 0) clearError();
      } else {
        showError(explainFailure(f.command, f.result));
      }
      break;
    case "PARAM_VALUE":
      state.params[f.param_id] = f.param_value;
      renderParams();
      break;
    case "MISSION_REQUEST_INT":
    case "MISSION_REQUEST":
      send("MISSION_ITEM_INT", missionItemFields(f.seq));
      break;
    case "MISSION_ACK":
      if (f.type === 0) log("Mission accepted");
      else showError(`Mission failed: result ${f.type}.`);
      break;
    case "MISSION_COUNT":
      state.downloadExpected = f.count;
      state.downloadGot = {};
      if (f.count === 0) {
        state.mission = [];
        renderMission();
      } else {
        for (let i = 0; i < f.count; i += 1) {
          send("MISSION_REQUEST_INT", {
            target_system: state.targetSystem,
            target_component: state.targetComponent,
            seq: i,
            mission_type: 0,
          });
        }
      }
      break;
    case "MISSION_ITEM_INT":
      state.downloadGot[f.seq] = {
        command: f.command,
        lat: f.x / 1e7,
        lon: f.y / 1e7,
        alt: f.z,
      };
      if (Object.keys(state.downloadGot).length >= state.downloadExpected && state.downloadExpected > 0) {
        state.mission = [];
        for (let i = 0; i < state.downloadExpected; i += 1) state.mission.push(state.downloadGot[i]);
        renderMission();
        send("MISSION_ACK", {
          target_system: state.targetSystem,
          target_component: state.targetComponent,
          type: 0,
          mission_type: 0,
        });
        log(`Downloaded ${state.mission.length} items`);
      }
      break;
    default:
      break;
  }
}

function renderParams() {
  const el = $("paramTable");
  el.innerHTML = Object.keys(state.params).sort().map((k) =>
    `<div><span>${k}</span><b>${Number(state.params[k]).toFixed(3)}</b></div>`
  ).join("");
}

function setPill(id, text, cls) {
  const el = $(id);
  el.textContent = text;
  el.className = "pill" + (cls ? " " + cls : "");
}

function renderStatus() {
  const age = state.lastHb ? (Date.now() - state.lastHb) / 1000 : 99;
  const live = age < 2.5;
  setPill("pillLink", live ? "LINK OK" : "LINK DOWN", live ? "ok" : "bad");
  setPill("pillMode", `MODE ${MODE_NAMES[state.mode] || "—"}`, live ? "ok" : "");
  setPill("pillArmed", state.armed ? "ARMED" : "DISARMED", state.armed ? "warn" : "");
  setPill("pillGps", `GPS ${state.sats} sat / fix ${state.gpsFix}`, state.gpsFix >= 3 ? "ok" : "warn");
  const batt = state.batteryV == null ? "BATT —" : `BATT ${state.batteryV.toFixed(1)} V  ${state.batteryPct}%`;
  setPill("pillBatt", batt, (state.batteryPct ?? 100) < 25 ? "bad" : "ok");

  $("tGs").textContent = `${msToCms(state.gs).toFixed(1)} cm/s`;
  $("tVs").textContent = `${msToCms(state.vs).toFixed(1)} cm/s`;
  $("tHdg").textContent = `${Math.round(state.heading)}°`;
  let homeDist = 0;
  if (state.lat != null && state.homeLat != null) {
    const [n, e] = latLonToNe(state.lat, state.lon);
    homeDist = Math.hypot(n, e);
  }
  $("tHome").textContent = `${homeDist.toFixed(1)} m`;
  const body = nedToBody(state.vn, state.ve, state.yaw);
  $("mapReadout").textContent = `N ${state.north.toFixed(2)}  E ${state.east.toFixed(2)}  ALT ${state.altRel.toFixed(2)}  vx ${msToCms(state.vn).toFixed(1)}  vy ${msToCms(state.ve).toFixed(1)} cm/s`;
  $("velNed").textContent = `vx ${msToCms(state.vn).toFixed(1)}  vy ${msToCms(state.ve).toFixed(1)}  vz ${msToCms(state.vd).toFixed(1)} cm/s`;
  $("velBody").textContent = `vx ${msToCms(body.vx).toFixed(1)}  vy ${msToCms(body.vy).toFixed(1)}  vz ${msToCms(state.vd).toFixed(1)} cm/s`;
  if (state.velocity.active) {
    const frameName = state.velocity.frame === MAV.FRAME_LOCAL_NED ? "NED" : "body";
    const left = state.velocity.until ? Math.max(0, state.velocity.until - Date.now()) : null;
    const remain = left == null ? "" : `  ${left} ms left`;
    $("velCmd").textContent = `${frameName}  vx ${msToCms(state.velocity.vx).toFixed(1)}  vy ${msToCms(state.velocity.vy).toFixed(1)}  vz ${msToCms(state.velocity.vz).toFixed(1)} cm/s${remain}`;
  } else {
    $("velCmd").textContent = "idle";
  }

  const rows = [
    ["Lat", state.lat?.toFixed(7) ?? "—"],
    ["Lon", state.lon?.toFixed(7) ?? "—"],
    ["Alt rel", `${state.altRel.toFixed(2)} m`],
    ["Alt AMSL", `${state.altAmsl.toFixed(1)} m`],
    ["Roll", `${(state.roll * 180 / Math.PI).toFixed(1)}°`],
    ["Pitch", `${(state.pitch * 180 / Math.PI).toFixed(1)}°`],
    ["Yaw", `${(state.yaw * 180 / Math.PI).toFixed(1)}°`],
    ["Vel N", `${msToCms(state.vn).toFixed(1)} cm/s`],
    ["Vel E", `${msToCms(state.ve).toFixed(1)} cm/s`],
    ["Vel D", `${msToCms(state.vd).toFixed(1)} cm/s`],
    ["Mission", `#${state.missionSeq}`],
    ["EKF", state.ekf == null ? "—" : `0x${state.ekf.toString(16)}`],
  ];
  $("telemList").innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join("");
}

function recordTrail() {
  const last = state.trail[state.trail.length - 1];
  if (last && Math.hypot(state.north - last.n, state.east - last.e) < 0.05) return;
  state.trail.push({ n: state.north, e: state.east });
  if (state.trail.length > 2500) state.trail.shift();
}

function drawMap() {
  const c = $("map");
  const rect = c.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const cssW = Math.max(1, Math.round(rect.width));
  const cssH = Math.max(1, Math.round(rect.height));
  if (c.width !== Math.round(cssW * dpr) || c.height !== Math.round(cssH * dpr)) {
    c.width = Math.round(cssW * dpr);
    c.height = Math.round(cssH * dpr);
  }
  const ctx = c.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const w = cssW, h = cssH;
  ctx.fillStyle = "#0c1218";
  ctx.fillRect(0, 0, w, h);
  const scale = mapScale(w, h);
  const cx = w / 2, cy = h / 2;
  const toXY = (n, e) => [cx + (e - state.east) * scale, cy - (n - state.north) * scale];
  const half = MAP_SPAN_M / 2;
  ctx.strokeStyle = "#223041";
  ctx.lineWidth = 1;
  const nMin = Math.floor(state.north - half);
  const nMax = Math.ceil(state.north + half);
  const eMin = Math.floor(state.east - half);
  const eMax = Math.ceil(state.east + half);
  for (let n = nMin; n <= nMax; n += 1) {
    const [, y] = toXY(n, state.east);
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
  }
  for (let e = eMin; e <= eMax; e += 1) {
    const [x] = toXY(state.north, e);
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke();
  }
  ctx.fillStyle = "#8ea0b5";
  ctx.font = "12px Segoe UI, sans-serif";
  ctx.fillText("4 m × 4 m", 8, 16);
  ctx.fillText("N", cx - 4, 16);
  ctx.fillText("E", w - 16, cy + 4);

  ctx.strokeStyle = "#3dcc8a";
  ctx.beginPath();
  state.mission.forEach((item, i) => {
    if (!item.lat && !item.lon) return;
    const [n, e] = latLonToNe(Number(item.lat), Number(item.lon));
    const [x, y] = toXY(n, e);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    ctx.fillStyle = "#3dcc8a";
    ctx.fillRect(x - 3, y - 3, 6, 6);
  });
  ctx.stroke();

  if (state.trail.length > 1) {
    ctx.strokeStyle = "#3ec6d8";
    ctx.lineWidth = 2;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.beginPath();
    state.trail.forEach((point, i) => {
      const [x, y] = toXY(point.n, point.e);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.lineWidth = 1;
  }

  const [hx, hy] = toXY(0, 0);
  ctx.fillStyle = "#e0b14a";
  ctx.beginPath(); ctx.arc(hx, hy, 5, 0, Math.PI * 2); ctx.fill();

  const [dx, dy] = toXY(state.north, state.east);
  ctx.save();
  ctx.translate(dx, dy);
  ctx.rotate(state.yaw);
  ctx.fillStyle = state.armed ? "#e15b5b" : "#3ec6d8";
  ctx.beginPath();
  ctx.moveTo(0, -10); ctx.lineTo(7, 8); ctx.lineTo(0, 4); ctx.lineTo(-7, 8);
  ctx.closePath(); ctx.fill();
  ctx.restore();
}

function drawHorizon() {
  const c = $("horizon");
  const ctx = c.getContext("2d");
  const w = c.width, h = c.height;
  ctx.save();
  ctx.clearRect(0, 0, w, h);
  ctx.translate(w / 2, h / 2);
  ctx.rotate(-state.roll);
  ctx.translate(0, state.pitch * 80);
  ctx.fillStyle = "#3a6ea5";
  ctx.fillRect(-w, -h, w * 2, h);
  ctx.fillStyle = "#6b4a2a";
  ctx.fillRect(-w, 0, w * 2, h);
  ctx.restore();
  ctx.strokeStyle = "#fff";
  ctx.beginPath(); ctx.moveTo(w / 2 - 30, h / 2); ctx.lineTo(w / 2 + 30, h / 2); ctx.stroke();
}

function drawCompass() {
  const c = $("compass");
  const ctx = c.getContext("2d");
  const w = c.width, h = c.height;
  ctx.clearRect(0, 0, w, h);
  ctx.save();
  ctx.translate(w / 2, h / 2);
  ctx.strokeStyle = "#8ea0b5";
  ctx.beginPath(); ctx.arc(0, 0, 70, 0, Math.PI * 2); ctx.stroke();
  ctx.rotate(-state.yaw);
  ctx.fillStyle = "#e15b5b";
  ctx.beginPath(); ctx.moveTo(0, -62); ctx.lineTo(8, 0); ctx.lineTo(-8, 0); ctx.fill();
  ctx.fillStyle = "#e7eef6";
  ctx.font = "12px sans-serif";
  ctx.fillText("N", -4, -74);
  ctx.restore();
}

function connect() {
  if (state.ws) {
    state.ws.onclose = null;
    state.ws.close();
  }
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/ws`);
  state.ws = ws;
  ws.onopen = () => {
    if (state.ws !== ws) return;
    log("UI connected to local GCS server");
    heartbeat();
    requestStreams();
    send("PARAM_REQUEST_LIST", {
      target_system: state.targetSystem,
      target_component: state.targetComponent,
    });
  };
  ws.onmessage = (ev) => {
    if (state.ws !== ws) return;
    const payload = JSON.parse(ev.data);
    if (payload.type === "hello") {
      state.targetSystem = payload.target_system || 1;
      state.targetComponent = payload.target_component || 1;
      log(`Relay ready, vehicle ${state.targetSystem}:${state.targetComponent}`);
      return;
    }
    if (payload.type === "mavlink") onMavlink(payload);
    if (payload.type === "relay_error" || payload.type === "gcs_error") log(payload.error);
  };
  ws.onclose = () => {
    if (state.ws !== ws) return;
    log("UI socket closed, retrying");
    setTimeout(connect, 1000);
  };
}

function bind() {
  const modeSelect = $("modeSelect");
  Object.keys(COPTER_MODES).forEach((name) => {
    const opt = document.createElement("option");
    opt.value = name;
    opt.textContent = name;
    modeSelect.appendChild(opt);
  });
  modeSelect.value = "GUIDED";

  $("btnArm").onclick = () => arm(false);
  $("btnDisarm").onclick = () => disarm(false);
  $("btnSetMode").onclick = () => setMode(modeSelect.value);
  $("btnTakeoff").onclick = takeoff;
  $("btnLoiter").onclick = () => {
    if (!state.armed) { showError("Loiter refused: arm and take off first."); return; }
    clearError();
    cmdLong(MAV.CMD_NAV_LOITER_UNLIM);
    log("Loiter");
  };
  $("btnRtl").onclick = () => {
    if (!state.armed) { showError("RTL refused: arm the vehicle first."); return; }
    clearError();
    cmdLong(MAV.CMD_NAV_RETURN_TO_LAUNCH);
    log("RTL");
  };
  $("btnLand").onclick = () => {
    if (!state.armed) { showError("Land refused: arm the vehicle first."); return; }
    clearError();
    cmdLong(MAV.CMD_NAV_LAND);
    log("Land");
  };
  $("btnYaw").onclick = () => {
    if (!state.armed) { showError("Yaw refused: arm the vehicle first."); return; }
    clearError();
    cmdLong(MAV.CMD_CONDITION_YAW, { p1: Number($("yawDeg").value), p2: 25, p3: 1, p4: 0 });
    log("Yaw command");
  };
  $("btnSpeed").onclick = () => {
    const speedCms = Number($("speedMs").value);
    if (!(speedCms > 0)) {
      showError("Set speed refused: speed must be greater than 0.");
      return;
    }
    if (!SPEED_MODES.has(state.mode)) {
      showError(`Set speed refused: current mode is ${modeName()}. Switch to GUIDED, AUTO, RTL, or FOLLOW first.`);
      return;
    }
    clearError();
    const speed = cmsToMs(speedCms);
    cmdLong(MAV.CMD_DO_CHANGE_SPEED, { p1: 1, p2: speed });
    log(`Speed command ${speedCms} cm/s`);
  };
  $("btnHome").onclick = () => {
    if (state.lat == null || state.gpsFix < 3) {
      showError("Set home refused: wait until GPS has a 3D fix.");
      return;
    }
    clearError();
    cmdLong(MAV.CMD_DO_SET_HOME, { p1: 1 });
    log("Set home to current location");
  };
  $("btnReboot").onclick = () => {
    if (!confirm("Reboot the flight controller?")) return;
    cmdLong(MAV.CMD_PREFLIGHT_REBOOT_SHUTDOWN, { p1: 1 });
  };
  const beginVelocity = (vxCms, vyCms, vzCms, frame, durationMs) => {
    if (!state.armed) {
      showError("Velocity refused: arm, set GUIDED, and take off first.");
      return false;
    }
    if (state.altRel < 1) {
      showError("Velocity refused: take off first.");
      return false;
    }
    if (state.mode !== COPTER_MODES.GUIDED) {
      showError("Velocity refused: current mode is " + modeName() + ". Set GUIDED first. Other modes ignore vx and vy.");
      return false;
    }
    clearError();
    clearVelocityTimer();
    const until = durationMs ? Date.now() + durationMs : 0;
    state.velocity = {
      vx: cmsToMs(vxCms),
      vy: cmsToMs(vyCms),
      vz: cmsToMs(vzCms),
      frame,
      active: true,
      until,
    };
    sendVelocity();
    if (durationMs) {
      velocityTimer = setTimeout(() => {
        stopVelocityStream();
        log(`Velocity stopped after ${durationMs} ms`);
      }, durationMs);
    }
    return true;
  };
  $("btnVelGo").onclick = () => {
    const vx = Number($("velVx").value);
    const vy = Number($("velVy").value);
    const vz = Number($("velVz").value);
    const durationMs = Number($("velMs").value);
    if (![vx, vy, vz, durationMs].every(Number.isFinite)) {
      showError("Velocity refused: vx, vy, vz, and on time must be numbers.");
      return;
    }
    if (Math.abs(vx) > 1000 || Math.abs(vy) > 1000 || Math.abs(vz) > 500) {
      showError("Velocity refused: keep vx and vy within ±1000 cm/s, and vz within ±500 cm/s.");
      return;
    }
    if (!(durationMs > 0)) {
      showError("Velocity refused: on time must be greater than 0 ms.");
      return;
    }
    const frame = Number($("velFrame").value);
    if (!beginVelocity(vx, vy, vz, frame, durationMs)) return;
    const frameName = frame === MAV.FRAME_LOCAL_NED ? "NED" : "body";
    log(`Velocity ${frameName} vx ${vx} vy ${vy} vz ${vz} cm/s for ${durationMs} ms`);
  };
  $("btnVelStop").onclick = () => {
    stopVelocityStream();
    log("Velocity stopped");
  };
  $("btnClearTrail").onclick = () => {
    state.trail = [];
  };
  $("btnHold").onclick = () => {
    stopVelocityStream();
    if (!state.armed || state.altRel < 1) {
      showError("Hold refused: arm, set GUIDED, and take off first.");
      return;
    }
    if (state.lat != null) guidedGoto(state.lat, state.lon, state.altRel);
  };
  $("btnParamRefresh").onclick = () => send("PARAM_REQUEST_LIST", {
    target_system: state.targetSystem, target_component: state.targetComponent,
  });
  $("btnParamSet").onclick = () => {
    const name = $("paramName").value.trim();
    const value = Number($("paramValue").value);
    if (!name) {
      showError("Set parameter refused: enter a parameter name.");
      return;
    }
    if (!Number.isFinite(value)) {
      showError("Set parameter refused: enter a numeric value.");
      return;
    }
    clearError();
    send("PARAM_SET", {
      target_system: state.targetSystem,
      target_component: state.targetComponent,
      param_id: name,
      param_value: value,
      param_type: MAV.PARAM_REAL32,
    });
    log(`Set ${name}=${value}`);
  };
  $("btnAddWp").onclick = () => {
    const origin = mapOrigin();
    const lat = state.lat ?? (origin ? origin[0] : 32.0853);
    const lon = state.lon ?? (origin ? origin[1] : 34.7818);
    state.mission.push({ command: MAV.CMD_NAV_WAYPOINT, lat, lon, alt: Math.max(5, state.altRel || 5) });
    renderMission();
  };
  $("btnMissionUpload").onclick = uploadMission;
  $("btnMissionDownload").onclick = downloadMission;
  $("btnMissionStart").onclick = () => {
    if (!state.armed) {
      showError("Start AUTO refused: arm the vehicle first.");
      return;
    }
    if (!confirm("Start mission in AUTO?")) return;
    clearError();
    cmdLong(MAV.CMD_MISSION_START, { p1: 0, p2: 0 });
    setMode("AUTO");
  };
  $("btnMissionClear").onclick = () => {
    send("MISSION_CLEAR_ALL", {
      target_system: state.targetSystem, target_component: state.targetComponent, mission_type: 0,
    });
    state.mission = [];
    renderMission();
  };

  $("missionBody").addEventListener("input", (ev) => {
    const t = ev.target;
    const i = Number(t.dataset.i);
    const k = t.dataset.k;
    if (Number.isNaN(i) || !k) return;
    state.mission[i][k] = k === "command" ? Number(t.value) : Number(t.value);
  });
  $("missionBody").addEventListener("click", (ev) => {
    const i = ev.target.dataset.del;
    if (i === undefined) return;
    state.mission.splice(Number(i), 1);
    renderMission();
  });

  $("map").addEventListener("click", (ev) => {
    const rect = $("map").getBoundingClientRect();
    const x = ev.clientX - rect.left;
    const y = ev.clientY - rect.top;
    const scale = mapScale(rect.width, rect.height);
    const east = state.east + (x - rect.width / 2) / scale;
    const north = state.north + (rect.height / 2 - y) / scale;
    const target = neToLatLon(north, east);
    if (!target) {
      showError("Map move refused: wait until GPS position is available.");
      return;
    }
    const [lat, lon] = target;
    const alt = Math.max(state.altRel || 0, Number($("takeoffAlt").value) || 5);
    guidedGoto(lat, lon, alt);
  });

  const pad = $("velPad");
  const startVel = (btn) => {
    const horizontal = btn.dataset.vx !== undefined;
    beginVelocity(
      horizontal ? Number(btn.dataset.vx) : 0,
      horizontal ? Number(btn.dataset.vy) : 0,
      btn.dataset.vz === undefined ? 0 : Number(btn.dataset.vz),
      MAV.FRAME_BODY_NED,
      0,
    );
  };
  const stopVel = () => stopVelocityStream();
  pad.querySelectorAll("button[data-vx], button[data-vz]").forEach((btn) => {
    btn.addEventListener("mousedown", () => startVel(btn));
    btn.addEventListener("mouseup", stopVel);
    btn.addEventListener("mouseleave", stopVel);
  });
}

function loop() {
  renderStatus();
  drawMap();
  drawHorizon();
  drawCompass();
  requestAnimationFrame(loop);
}

bind();
defaultMission();
connect();
loop();
setInterval(heartbeat, 1000);
setInterval(sendVelocity, 100);
setInterval(() => {
  if (state.connected && state.homeLat == null) requestHome();
}, 2000);
