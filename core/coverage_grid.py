import math
import numpy as np
from __future__ import annotations
from core.environment import Environment
from shapely.geometry import Point

# Defines the CoverageGrid class which maintains a grid representation of the environment for tracking
# which areas have been covered by the robot. It provides methods to mark cells as covered based on the
# robot's footprint and to calculate coverage metrics.
class CoverageGrid:
    def __init__(self, environment: Environment, resolution: float):
        self.resolution = resolution
        bounds = environment.free_space.bounds  # (minx, miny, maxx, maxy)
        self.xmin, self.ymin, self.xmax, self.ymax = bounds

        self.cols = math.ceil((self.xmax - self.xmin) / resolution)
        self.rows = math.ceil((self.ymax - self.ymin) / resolution)
        self.grid = np.zeros((self.rows, self.cols), dtype=bool)

        # Pre-compute which cells are inside the free space
        self.cleanable_mask = np.zeros((self.rows, self.cols), dtype=bool)
        free = environment.free_space
        for row in range(self.rows):
            for col in range(self.cols):
                cx, cy = self._cell_centre(col, row)
                if free.contains(Point(cx, cy)):
                    self.cleanable_mask[row, col] = True

        self.cleanable_count = int(self.cleanable_mask.sum())

    # Convert cell indices to world coordinates (cell center)
    def _cell_centre(self, col: int, row: int) -> tuple[float, float]:
        x = self.xmin + (col + 0.5) * self.resolution
        y = self.ymin + (row + 0.5) * self.resolution
        return x, y

    # Convert world coordinates to cell indices
    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        col = int((x - self.xmin) / self.resolution)
        row = int((y - self.ymin) / self.resolution)
        return col, row

    # Marks cleanable cells within robot circle. Returns newly cleaned cells.
    def mark_robot_footprint(self, x: float, y: float, radius: float) -> list[tuple[int, int]]:
        r_cells = math.ceil(radius / self.resolution)
        col_c, row_c = self.world_to_cell(x, y)
        new_cells: list[tuple[int, int]] = []

        for dr in range(-r_cells, r_cells + 1):
            row = row_c + dr
            if row < 0 or row >= self.rows:
                continue
            for dc in range(-r_cells, r_cells + 1):
                col = col_c + dc
                if col < 0 or col >= self.cols:
                    continue
                if not self.cleanable_mask[row, col]:
                    continue
                cx, cy = self._cell_centre(col, row)
                dist = math.hypot(cx - x, cy - y)
                if dist <= radius:
                    if not self.grid[row, col]:
                        self.grid[row, col] = True
                        new_cells.append((col, row))
        return new_cells

    # Returns all cleanable cells currently under the robot footprint.
    def dirty_cells(self, x: float, y: float, radius: float) -> list[tuple[int, int]]:
        r_cells = math.ceil(radius / self.resolution)
        col_c, row_c = self.world_to_cell(x, y)
        cells: list[tuple[int, int]] = []
        for dr in range(-r_cells, r_cells + 1):
            row = row_c + dr
            if row < 0 or row >= self.rows:
                continue
            for dc in range(-r_cells, r_cells + 1):
                col = col_c + dc
                if col < 0 or col >= self.cols:
                    continue
                if not self.cleanable_mask[row, col]:
                    continue
                cx, cy = self._cell_centre(col, row)
                if math.hypot(cx - x, cy - y) <= radius:
                    cells.append((col, row))
        return cells

    # Calculate the fraction of cleanable cells that have been covered.
    def coverage_fraction(self) -> float:
        if self.cleanable_count == 0:
            return 0.0
        return float(self.grid[self.cleanable_mask].sum()) / self.cleanable_count
