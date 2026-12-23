import math
from pathlib import Path

import mujoco

MM_TO_M = 1e-3

HALF_OBSTACLE_HEIGHT = 200.0 * MM_TO_M
HALF_WALL_HEIGHT = 200.0 * MM_TO_M
HALF_WALL_THICKNESS = 4.0 * MM_TO_M

OBSTACLE_RGBA = [1.0, 0.475, 0.0, 1.0]
WALL_RGBA = [0.7, 0.7, 0.7, 1.0]

MODELS_DIR = Path(__file__).resolve().parent / "models"
INPUT_XML = MODELS_DIR / "nuevo_robot.xml"
OUTPUT_XML = MODELS_DIR / "nuevo_environment.xml"

Point2D = tuple[float, float]
WallSegment = tuple[Point2D, Point2D]
CylinderObstacle = tuple[float, float, float]

# Obstacle list specified as tuples of (x, y, radius)
OBSTACLES_MM: list[CylinderObstacle] = [
    (-400.0, 500.0, 100.0),
    (400.0, 1500.0, 100.0),
    (-400.0, 2500.0, 100.0),
]

# Wall list specified as tuples of (x, y) endpoint tuples
WALLS_MM: list[WallSegment] = [
    ((-1000.0, 0.0), (-1000.0, 3000.0)),
    ((1000.0, 0.0), (1000.0, 3000.0)),
]

def main() -> None:
    spec = mujoco.MjSpec.from_file(str(INPUT_XML))
    spec.modelname = OUTPUT_XML.stem

    for i, (x_mm, y_mm, r_mm) in enumerate(OBSTACLES_MM):
        if r_mm <= 0.0:
            raise ValueError(f"obstacle_{i} radius must be positive, got {r_mm} mm")
        spec.worldbody.add_geom(
            name=f"obstacle_{i}",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            pos=[x_mm * MM_TO_M, y_mm * MM_TO_M, HALF_OBSTACLE_HEIGHT],
            size=[r_mm * MM_TO_M, HALF_OBSTACLE_HEIGHT, 0.0],
            rgba=OBSTACLE_RGBA,
        )

    for i, ((x1_mm, y1_mm), (x2_mm, y2_mm)) in enumerate(WALLS_MM):
        x1, y1 = x1_mm * MM_TO_M, y1_mm * MM_TO_M
        x2, y2 = x2_mm * MM_TO_M, y2_mm * MM_TO_M
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        if length == 0.0:
            raise ValueError(
                f"wall_{i} has zero length: ({x1_mm}, {y1_mm}) -> ({x2_mm}, {y2_mm})"
            )

        yaw = math.atan2(dy, dx)
        half_yaw = 0.5 * yaw
        spec.worldbody.add_geom(
            name=f"wall_{i}",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[0.5 * (x1 + x2), 0.5 * (y1 + y2), HALF_WALL_HEIGHT],
            quat=[math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)],
            size=[0.5 * length, HALF_WALL_THICKNESS, HALF_WALL_HEIGHT],
            rgba=WALL_RGBA,
        )

    model = spec.compile()
    OUTPUT_XML.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT_XML.write_text(spec.to_xml(), encoding="utf-8")


if __name__ == "__main__":
    main()
