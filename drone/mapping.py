"""Export a FAST-LIO2 room map as reviewable 3D models."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

MAP_VOXEL = 0.10


def lio_to_enu(points_lio: np.ndarray) -> np.ndarray:
    # FAST-LIO2 starts in the initial lidar frame: x north, y west, z up.
    if points_lio.size == 0:
        return np.zeros((0, 3), dtype=np.float64)
    east = -points_lio[:, 1]
    north = points_lio[:, 0]
    up = points_lio[:, 2]
    return np.column_stack((east, north, up))


def write_ply(path: Path, points: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="ascii") as handle:
        handle.write("ply\nformat ascii 1.0\n")
        handle.write(f"element vertex {len(points)}\n")
        handle.write("property float x\nproperty float y\nproperty float z\n")
        handle.write("end_header\n")
        for x, y, z in points:
            handle.write(f"{x:.4f} {y:.4f} {z:.4f}\n")


def write_obj(path: Path, points: np.ndarray, voxel: float = MAP_VOXEL) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    occupied = {tuple(np.floor(point / voxel).astype(int)) for point in points}
    vertices: list[tuple[float, float, float]] = []
    faces: list[tuple[int, int, int, int]] = []
    offsets = (
        (0, 0, 0),
        (1, 0, 0),
        (1, 1, 0),
        (0, 1, 0),
        (0, 0, 1),
        (1, 0, 1),
        (1, 1, 1),
        (0, 1, 1),
    )
    cube_faces = (
        (0, 1, 2, 3),
        (4, 7, 6, 5),
        (0, 4, 5, 1),
        (1, 5, 6, 2),
        (2, 6, 7, 3),
        (3, 7, 4, 0),
    )
    for ix, iy, iz in occupied:
        base = len(vertices) + 1
        for dx, dy, dz in offsets:
            vertices.append(((ix + dx) * voxel, (iy + dy) * voxel, (iz + dz) * voxel))
        for a, b, c, d in cube_faces:
            faces.append((base + a, base + b, base + c, base + d))
    with path.open("w", encoding="ascii") as handle:
        handle.write("# FAST-LIO2 office map\n")
        for x, y, z in vertices:
            handle.write(f"v {x:.4f} {y:.4f} {z:.4f}\n")
        for a, b, c, d in faces:
            handle.write(f"f {a} {b} {c} {d}\n")


def write_html(path: Path, points: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    sample = points
    if len(sample) > 25000:
        sample = sample[:: max(1, len(sample) // 25000)]
    payload = json.dumps(np.round(sample, 3).tolist())
    html = f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <title>FAST-LIO2 office map</title>
  <style>
    html, body {{ margin: 0; height: 100%; background: #0b1016; color: #e7eef6; font: 14px sans-serif; }}
    #info {{ position: absolute; left: 12px; top: 12px; background: rgba(12,17,23,.8); padding: 8px 10px; border-radius: 6px; }}
    canvas {{ width: 100%; height: 100%; display: block; }}
  </style>
</head>
<body>
  <div id="info">FAST-LIO2 map · {len(points)} voxels · drag to orbit</div>
  <script type="importmap">
    {{ "imports": {{ "three": "https://unpkg.com/three@0.170.0/build/three.module.js", "three/addons/": "https://unpkg.com/three@0.170.0/examples/jsm/" }} }}
  </script>
  <script type="module">
    import * as THREE from "three";
    import {{ OrbitControls }} from "three/addons/controls/OrbitControls.js";
    const points = {payload};
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0b1016);
    const camera = new THREE.PerspectiveCamera(55, innerWidth / innerHeight, 0.05, 80);
    camera.position.set(8, 7, 9);
    const renderer = new THREE.WebGLRenderer({{ antialias: true }});
    renderer.setSize(innerWidth, innerHeight);
    document.body.appendChild(renderer.domElement);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.target.set(0, 1.2, 0);
    scene.add(new THREE.GridHelper(16, 16, 0x334155, 0x1f2937));
    const geom = new THREE.BufferGeometry();
    const arr = new Float32Array(points.length * 3);
    points.forEach((p, i) => {{
      arr[i*3] = p[0];
      arr[i*3+1] = p[2];
      arr[i*3+2] = -p[1];
    }});
    geom.setAttribute("position", new THREE.BufferAttribute(arr, 3));
    scene.add(new THREE.Points(geom, new THREE.PointsMaterial({{ color: 0x7ad7ff, size: 0.06 }})));
    addEventListener("resize", () => {{
      camera.aspect = innerWidth / innerHeight;
      camera.updateProjectionMatrix();
      renderer.setSize(innerWidth, innerHeight);
    }});
    (function animate() {{
      controls.update();
      renderer.render(scene, camera);
      requestAnimationFrame(animate);
    }})();
  </script>
</body>
</html>
"""
    path.write_text(html, encoding="utf-8")


def export_map(points_lio: np.ndarray, out_dir: Path) -> dict[str, Path]:
    points = lio_to_enu(points_lio)
    outputs = {
        "ply": out_dir / "office_fastlio.ply",
        "obj": out_dir / "office_fastlio.obj",
        "html": out_dir / "office_fastlio.html",
    }
    write_ply(outputs["ply"], points)
    write_obj(outputs["obj"], points)
    write_html(outputs["html"], points)
    return outputs
