"""Axis-aligned office model used by the lidar and the 3D viewer."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Box:
    name: str
    xmin: float
    ymin: float
    zmin: float
    xmax: float
    ymax: float
    zmax: float
    color: str
    reflectivity: int = 80

    def as_dict(self) -> dict:
        return {
            "name": self.name,
            "min": [self.xmin, self.ymin, self.zmin],
            "max": [self.xmax, self.ymax, self.zmax],
            "color": self.color,
        }


def office_boxes() -> list[Box]:
    """A 12 m x 8 m x 2.8 m office with furniture and equipment."""
    boxes = [
        Box("floor", -6.0, -4.0, -0.05, 6.0, 4.0, 0.0, "#8d8a82", 40),
        Box("ceiling", -6.0, -4.0, 2.8, 6.0, 4.0, 2.9, "#d9d4c8", 70),
        Box("wall_south", -6.0, -4.1, 0.0, 6.0, -4.0, 2.8, "#cfc6b8", 60),
        Box("wall_north", -6.0, 4.0, 0.0, 6.0, 4.1, 2.8, "#cfc6b8", 60),
        Box("wall_west", -6.1, -4.0, 0.0, -6.0, 4.0, 2.8, "#c5bbae", 60),
        Box("wall_east", 6.0, -4.0, 0.0, 6.1, 4.0, 2.8, "#c5bbae", 60),
        Box("landing_pad", -0.4, -0.4, 0.0, 0.4, 0.4, 0.02, "#3d5a40", 50),
        Box("desk_a", -4.6, 1.6, 0.0, -2.6, 2.6, 0.75, "#8b5a2b", 55),
        Box("monitor_a", -4.1, 2.35, 0.75, -3.3, 2.45, 1.25, "#22262b", 20),
        Box("chair_a", -3.9, 1.0, 0.0, -3.3, 1.5, 0.95, "#2f3b4a", 35),
        Box("desk_b", 2.4, 1.6, 0.0, 4.6, 2.6, 0.75, "#8b5a2b", 55),
        Box("monitor_b", 3.1, 2.35, 0.75, 3.9, 2.45, 1.25, "#22262b", 20),
        Box("chair_b", 3.2, 1.0, 0.0, 3.8, 1.5, 0.95, "#2f3b4a", 35),
        Box("desk_c", -4.6, -2.7, 0.0, -2.4, -1.7, 0.75, "#7a4e28", 55),
        Box("pc_tower", -2.7, -2.55, 0.0, -2.45, -2.15, 0.45, "#1b1f24", 25),
        Box("chair_c", -3.8, -1.5, 0.0, -3.2, -1.0, 0.95, "#3b2f2a", 35),
        Box("meeting_table", 1.4, -1.3, 0.0, 3.8, 0.3, 0.74, "#6d4c41", 50),
        Box("chair_m1", 1.6, -1.8, 0.0, 2.1, -1.35, 0.9, "#37474f", 35),
        Box("chair_m2", 3.1, -1.8, 0.0, 3.6, -1.35, 0.9, "#37474f", 35),
        Box("chair_m3", 1.6, 0.35, 0.0, 2.1, 0.8, 0.9, "#37474f", 35),
        Box("chair_m4", 3.1, 0.35, 0.0, 3.6, 0.8, 0.9, "#37474f", 35),
        Box("cabinet", 5.2, -3.6, 0.0, 5.9, -2.4, 1.8, "#546e7a", 45),
        Box("shelf", -5.9, -0.6, 0.0, -5.3, 1.2, 2.0, "#6d4c41", 50),
        Box("sofa", -1.4, 3.1, 0.0, 1.4, 3.85, 0.85, "#455a64", 40),
        Box("plant_pot", 5.3, 3.2, 0.0, 5.7, 3.6, 0.35, "#6d4c41", 45),
        Box("plant", 5.25, 3.15, 0.35, 5.75, 3.65, 1.3, "#2e7d32", 30),
        Box("whiteboard", -1.2, 3.95, 0.9, 1.2, 4.0, 2.1, "#eceff1", 90),
        Box("server_rack", 5.15, 0.4, 0.0, 5.9, 1.3, 1.9, "#263238", 25),
        Box("printer", -5.7, -3.6, 0.0, -4.9, -3.1, 0.7, "#90a4ae", 40),
        Box("water_cooler", 4.9, -1.5, 0.0, 5.3, -1.1, 1.2, "#b0bec5", 50),
    ]
    return boxes
