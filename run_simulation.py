"""
run_simulation.py  —  CLI entry point for the coverage path planning emulator.

Usage:
  python run_simulation.py --environment environments/simple_room.json \
                           --algorithm boustrophedon \
                           --output output/run.out

  python run_simulation.py --list-algorithms
"""

import argparse
import sys
import time
from pathlib import Path

# Allow imports from the project root
sys.path.insert(0, str(Path(__file__).parent))

from core.environment import Environment
from core.robot import Robot
from core.coverage_grid import CoverageGrid
from core.simulator import Simulator
from algorithms import discover_algorithms


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Coverage path planning emulator for circular robots."
    )
    parser.add_argument(
        "--environment", "-e",
        help="Path to environment JSON file.",
    )
    parser.add_argument(
        "--algorithm", "-a",
        help="Algorithm name (use --list-algorithms to see available ones).",
    )
    parser.add_argument(
        "--output", "-o",
        default=None,
        help="Output .out file path. Defaults to output/<env>_<algo>.out",
    )
    parser.add_argument(
        "--robot-radius", type=float, default=0.15,
        help="Robot radius in metres (default: 0.15).",
    )
    parser.add_argument(
        "--grid-resolution", type=float, default=0.05,
        help="Coverage grid cell size in metres (default: 0.05).",
    )
    parser.add_argument(
        "--dt", type=float, default=0.1,
        help="Simulation timestep in seconds (default: 0.1).",
    )
    parser.add_argument(
        "--max-steps", type=int, default=100_000,
        help="Maximum simulation steps (safety cutoff, default: 100000).",
    )
    parser.add_argument(
        "--list-algorithms", action="store_true",
        help="List all available algorithms and exit.",
    )

    args = parser.parse_args()

    # Discover available algorithms
    registry = discover_algorithms()

    if args.list_algorithms:
        if not registry:
            print("No algorithms found in algorithms/")
        else:
            print("Available algorithms:")
            for name in sorted(registry):
                print(f"  {name}")
        return

    # Validate required args
    if not args.environment:
        parser.error("--environment is required (use --list-algorithms to see algorithms).")
    if not args.algorithm:
        parser.error("--algorithm is required (use --list-algorithms to see options).")
    if args.algorithm not in registry:
        print(f"Unknown algorithm '{args.algorithm}'. Available: {sorted(registry)}")
        sys.exit(1)

    # Determine output path
    env_stem = Path(args.environment).stem
    output_path = args.output or f"output/{env_stem}_{args.algorithm}.out"
    Path(output_path).parent.mkdir(parents=True, exist_ok=True)

    # Load environment
    print(f"Loading environment: {args.environment}")
    env = Environment.from_json(args.environment)
    print(f"  Room '{env.name}' | obstacles: {len(env.obstacles)}")

    # Build robot and grid
    robot = Robot(radius=args.robot_radius)
    print(f"  Robot radius: {args.robot_radius} m")

    print(f"  Building coverage grid (resolution={args.grid_resolution} m)…")
    t0 = time.time()
    grid = CoverageGrid(env, args.grid_resolution)
    print(f"  Grid: {grid.cols}×{grid.rows} cells "
          f"| cleanable cells: {grid.cleanable_count} "
          f"({time.time()-t0:.1f}s)")

    # Instantiate algorithm
    AlgoClass = registry[args.algorithm]
    print(f"  Planning waypoints for '{args.algorithm}'…")
    t0 = time.time()
    algo = AlgoClass(env, args.robot_radius)
    print(f"  Waypoints: {len(algo._waypoints)} ({time.time()-t0:.1f}s)")

    # Run simulation
    sim = Simulator(env, robot, grid, algo, dt=args.dt, max_steps=args.max_steps)
    print(f"\nRunning simulation (max {args.max_steps} steps, dt={args.dt}s)…")
    t0 = time.time()
    result = sim.run(output_path)
    wall = time.time() - t0

    # Report
    sep = "-" * 50
    print(f"\n{sep}")
    print(f"  Frames simulated : {result.total_frames}")
    print(f"  Simulated time   : {result.elapsed_world_time:.1f} s")
    print(f"  Final coverage   : {result.final_coverage*100:.2f} %")
    print(f"  Wall-clock time  : {wall:.1f} s")
    print(f"  Output file      : {result.output_path}")
    print(sep)


if __name__ == "__main__":
    main()
