import time
from __future__ import annotations
from algorithms.base import AlgorithmDone
from dataclasses import dataclass
from core.environment import Environment
from core.robot import Robot
from core.coverage_grid import CoverageGrid
from core.collision import check_collision
from pathlib import Path

VERSION = "1.0"

@dataclass
class SimulationResult:
    total_frames: int
    final_coverage: float
    elapsed_world_time: float
    output_path: str

# Simulator class to run the simulation loop and record results
class Simulator:
    def __init__(
        self,
        environment: Environment,
        robot: Robot,
        grid: CoverageGrid,
        algorithm,
        dt: float = 0.1,
        max_steps: int = 100_000,
    ):
        self.environment = environment
        self.robot = robot
        self.grid = grid
        self.algorithm = algorithm
        self.dt = dt
        self.max_steps = max_steps

    # Main simulation loop
    def run(self, output_path: str) -> SimulationResult:
        env = self.environment
        robot = self.robot
        grid = self.grid
        algo = self.algorithm

        # Place robot at start position
        robot.place(*env.robot_start, env.robot_start_heading)

        frames: list[str] = []
        step = 0
        wall_start = time.time()

        while step < self.max_steps:
            state = robot.state

            # Mark initial footprint on first step
            if step == 0:
                new_cells = grid.mark_robot_footprint(state.x, state.y, robot.radius)
            else:
                new_cells = []

            try:
                lin_vel, ang_vel = algo.next_action(state, grid, env)
            except AlgorithmDone:
                break

            proposed = robot.step(lin_vel, ang_vel, self.dt)

            if check_collision(proposed.x, proposed.y, robot.radius, env):
                algo.on_collision(state, grid, env)
            else:
                robot.commit(proposed)
                new_cells += grid.mark_robot_footprint(
                    robot.state.x, robot.state.y, robot.radius
                )

            dirty = grid.dirty_cells(robot.state.x, robot.state.y, robot.radius)
            coverage = grid.coverage_fraction()

            dirty_str = ",".join(f"{c}:{r}" for c, r in dirty)
            new_str = ",".join(f"{c}:{r}" for c, r in new_cells)

            frames.append(
                f"FRAME {step} "
                f"X {robot.state.x:.4f} "
                f"Y {robot.state.y:.4f} "
                f"HEADING {robot.state.heading:.4f} "
                f"SPEED {robot.state.speed:.4f} "
                f"DIRTY_CELLS {dirty_str} "
                f"NEW_CELLS {new_str} "
                f"COVERAGE {coverage:.6f}\n"
            )

            step += 1

        elapsed = time.time() - wall_start
        total_frames = step
        final_coverage = grid.coverage_fraction()
        world_time = total_frames * self.dt

        # Build header
        bounds = env.free_space.bounds
        header_lines = [
            f"# COVERAGE_PATH_PLANNER v{VERSION}\n",
            f"# ENVIRONMENT {env.name}\n",
            f"# ALGORITHM {algo.name}\n",
            f"# ROBOT_RADIUS {robot.radius}\n",
            f"# GRID_RESOLUTION {grid.resolution}\n",
            f"# GRID_COLS {grid.cols}\n",
            f"# GRID_ROWS {grid.rows}\n",
            f"# BOUNDS_XMIN {bounds[0]}\n",
            f"# BOUNDS_YMIN {bounds[1]}\n",
            f"# BOUNDS_XMAX {bounds[2]}\n",
            f"# BOUNDS_YMAX {bounds[3]}\n",
            f"# DT {self.dt}\n",
            f"# TOTAL_FRAMES {total_frames}\n",
            f"# FINAL_COVERAGE {final_coverage:.6f}\n",
            f"# WALL_CLOCK_SECONDS {elapsed:.2f}\n",
            "# END_HEADER\n",
        ]

        Path(output_path).parent.mkdir(parents=True, exist_ok=True)
        with open(output_path, "w", encoding="utf-8") as f:
            f.writelines(header_lines)
            f.writelines(frames)

        return SimulationResult(
            total_frames=total_frames,
            final_coverage=final_coverage,
            elapsed_world_time=world_time,
            output_path=output_path,
        )
