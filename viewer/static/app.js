import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const canvas = document.getElementById("view");
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b1016);
scene.fog = new THREE.Fog(0x0b1016, 18, 36);

const camera = new THREE.PerspectiveCamera(55, 1, 0.05, 80);
camera.position.set(8.5, 6.2, 9.5);

const controls = new OrbitControls(camera, canvas);
controls.target.set(0, 1.1, 0);
controls.enableDamping = true;

scene.add(new THREE.HemisphereLight(0xf2efe6, 0x2a3340, 0.9));
const sun = new THREE.DirectionalLight(0xffffff, 0.7);
sun.position.set(4, 8, 3);
scene.add(sun);
scene.add(new THREE.GridHelper(16, 16, 0x334155, 0x1f2937));

const office = new THREE.Group();
scene.add(office);

const drone = new THREE.Group();
const body = new THREE.Mesh(
  new THREE.BoxGeometry(0.28, 0.08, 0.28),
  new THREE.MeshStandardMaterial({ color: 0x3ec6d8, metalness: 0.2, roughness: 0.4 })
);
const lidar = new THREE.Mesh(
  new THREE.CylinderGeometry(0.05, 0.05, 0.06, 16),
  new THREE.MeshStandardMaterial({ color: 0xf4d35e })
);
lidar.position.y = 0.07;
drone.add(body, lidar);
scene.add(drone);

const trailGeom = new THREE.BufferGeometry();
const trailLine = new THREE.Line(trailGeom, new THREE.LineBasicMaterial({ color: 0x3dcc8a }));
scene.add(trailLine);
const trail = [];

const pointsGeom = new THREE.BufferGeometry();
const pointsMat = new THREE.PointsMaterial({ color: 0xffcc66, size: 0.035, sizeAttenuation: true });
const cloud = new THREE.Points(pointsGeom, pointsMat);
scene.add(cloud);

function simToThree(x, y, z) {
  // Sim: x east, y north, z up. Three: x east, y up, z south.
  return new THREE.Vector3(x, z, -y);
}

function addBox(box) {
  const min = box.min;
  const max = box.max;
  const sx = Math.max(0.02, max[0] - min[0]);
  const sy = Math.max(0.02, max[2] - min[2]);
  const sz = Math.max(0.02, max[1] - min[1]);
  const mesh = new THREE.Mesh(
    new THREE.BoxGeometry(sx, sy, sz),
    new THREE.MeshStandardMaterial({
      color: box.color,
      transparent: box.name.startsWith("wall") || box.name === "ceiling",
      opacity: box.name === "ceiling" ? 0.18 : box.name.startsWith("wall") ? 0.35 : 1,
      roughness: 0.8,
    })
  );
  const cx = (min[0] + max[0]) / 2;
  const cy = (min[1] + max[1]) / 2;
  const cz = (min[2] + max[2]) / 2;
  mesh.position.copy(simToThree(cx, cy, cz));
  mesh.name = box.name;
  office.add(mesh);
}

function resize() {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  renderer.setSize(width, height, false);
  camera.aspect = width / Math.max(1, height);
  camera.updateProjectionMatrix();
}
window.addEventListener("resize", resize);
resize();

function animate() {
  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(animate);
}
animate();

function setText(id, value) {
  document.getElementById(id).textContent = value;
}

function applyState(state) {
  const pos = simToThree(state.x, state.y, state.z);
  drone.position.copy(pos);
  drone.rotation.y = -state.yaw;
  trail.push(pos.clone());
  if (trail.length > 400) trail.shift();
  trailGeom.setFromPoints(trail);

  const hits = state.lidar_points || [];
  const arr = new Float32Array(hits.length * 3);
  hits.forEach((p, i) => {
    const v = simToThree(p[0], p[1], p[2]);
    arr[i * 3] = v.x;
    arr[i * 3 + 1] = v.y;
    arr[i * 3 + 2] = v.z;
  });
  pointsGeom.setAttribute("position", new THREE.BufferAttribute(arr, 3));
  pointsGeom.computeBoundingSphere();

  setText("armed", state.armed ? "yes" : "no");
  setText("mode", state.mode);
  setText("x", `${state.x.toFixed(2)} m`);
  setText("y", `${state.y.toFixed(2)} m`);
  setText("z", `${state.z.toFixed(2)} m`);
  setText("yaw", `${((state.yaw * 180) / Math.PI).toFixed(1)} deg`);
  const source = state.pos_source === "optical_flow" ? "optical flow" : "FAST-LIO2";
  setText("posSource", source);
  setText("estX", `${state.est_x.toFixed(2)} m`);
  setText("estY", `${state.est_y.toFixed(2)} m`);
  setText("estZ", `${state.est_z.toFixed(2)} m`);
  setText("lidarCount", String(state.lidar_count));
  setText("imuCount", String(state.imu_count));
  setText("hitCount", String(hits.length));
  const toggle = document.getElementById("lioToggle");
  const note = document.getElementById("lioNote");
  const enabled = Boolean(state.lio_enable);
  toggle.textContent = enabled ? "Disable FAST-LIO2" : "Enable FAST-LIO2";
  toggle.classList.toggle("off", !enabled);
  toggle.dataset.enabled = enabled ? "1" : "0";
  if (!enabled) {
    note.textContent = "FAST-LIO2 is off. The controller is using very noisy optical flow for x, y, z.";
  } else if (!state.lio_usable) {
    note.textContent = "FAST-LIO2 is not working. The controller is using very noisy optical flow for x, y, z.";
  } else {
    note.textContent = "FAST-LIO2 is on. If it is disabled or not working, x, y, z come from noisy optical flow.";
  }
}

let socket = null;

function connect() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/ws`);
  socket = ws;
  const link = document.getElementById("link");
  ws.onopen = () => {
    link.textContent = "live";
    link.classList.add("live");
  };
  ws.onclose = () => {
    link.textContent = "disconnected";
    link.classList.remove("live");
    setTimeout(connect, 1000);
  };
  ws.onmessage = (event) => {
    const msg = JSON.parse(event.data);
    if (msg.type === "world") {
      while (office.children.length) office.remove(office.children[0]);
      msg.boxes.forEach(addBox);
    } else if (msg.type === "state") {
      applyState(msg);
    } else if (msg.type === "crash") {
      const crash = document.getElementById("crash");
      crash.hidden = false;
      crash.textContent = msg.message;
      document.getElementById("link").textContent = "crashed";
      document.getElementById("link").classList.remove("live");
      document.getElementById("lioToggle").disabled = true;
    }
  };
}

document.getElementById("lioToggle").addEventListener("click", () => {
  if (!socket || socket.readyState !== WebSocket.OPEN) return;
  const enabled = document.getElementById("lioToggle").dataset.enabled !== "1";
  socket.send(JSON.stringify({ type: "set_lio", enabled }));
});
connect();
