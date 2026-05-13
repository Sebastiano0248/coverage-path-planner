from __future__ import annotations
import json
import shapely
from pathlib import Path
from shapely.geometry import Polygon, Point, MultiLineString
from shapely.ops import unary_union

# Defines the Environment class which encapsulates the map geometry, robot start state,
# and provides utilities for collision checking and free space representation.
class Environment:
    def __init__(
        self,
        name: str,
        boundary: Polygon,
        obstacles: list[Polygon],
        robot_start: tuple[float, float],
        robot_start_heading: float,
    ):
        self.name = name
        self.boundary = boundary
        self.obstacles = obstacles
        self.free_space: Polygon = boundary.difference(unary_union(obstacles)) if obstacles else boundary
        self.robot_start = robot_start
        self.robot_start_heading = robot_start_heading

        # Pre-compute wall geometry for collision checks
        lines = [boundary.exterior]
        for obs in obstacles:
            lines.append(obs.exterior)
        self.wall_geometry = MultiLineString([list(r.coords) for r in lines])
        shapely.prepare(self.wall_geometry)
        shapely.prepare(self.free_space)

    # Parse environment from JSON file
    @classmethod
    def from_json(cls, path: str) -> "Environment":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        boundary = Polygon(data["boundary"])
        obstacles = [Polygon(obs) for obs in data.get("obstacles", [])]
        robot_start = tuple(data["robot_start"])
        robot_start_heading = float(data.get("robot_start_heading", 0.0))
        env = cls(data["name"], boundary, obstacles, robot_start, robot_start_heading)
        return env

    # Check if a circular robot at (x, y) with given radius is in a valid position (not colliding with walls)
    def is_valid_position(self, x: float, y: float, radius: float) -> bool:
        circle = Point(x, y).buffer(radius, resolution=16)
        return self.free_space.contains(circle)
