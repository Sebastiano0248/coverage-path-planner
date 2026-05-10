from __future__ import annotations
import math
from shapely.geometry import LineString, Point

from algorithms.base import BaseAlgorithm, AlgorithmDone
from core.environment import Environment
from core.robot import RobotState
from core.coverage_grid import CoverageGrid


class BoustrophedonAlgorithm(BaseAlgorithm):
    """Zigzag/lawnmower coverage: sweeps the room in parallel horizontal strips.

    Navigation is cardinal (E/W sweeps, N/S row transitions).  A small inward
    margin keeps waypoints away from the drivable boundary, preventing the robot
    circle from clipping room walls during approach/sweep.

    For non-convex rooms or rooms with obstacles, same-row segment gaps are
    bridged via a detour through a nearby row where the path is unobstructed.
    Row-to-row transits that fall outside the drivable region are re-routed via
    an alternate approach point at the previous row's y.
    """

    name = "boustrophedon"

    OVERLAP_FACTOR = 0.9      # stripe spacing = 2*r * OVERLAP_FACTOR (10% overlap)
    SCAN_MARGIN = 0.03        # m — inward margin; must be > ARRIVAL_THRESHOLD to survive undershoot
    CRUISE_SPEED = 0.3        # m/s forward
    TURN_SPEED = 1.5          # rad/s max angular velocity
    TURN_GAIN = 8.0           # proportional gain (rad/s per rad)
    ALIGN_THRESHOLD = 0.10    # rad — robot doesn't move until heading is within 6° of target
    Y_ALIGN_THRESHOLD = 0.02  # m — switch from N/S to E/W sweep when y is within 2 cm
    ARRIVAL_THRESHOLD = 0.02  # m — waypoint considered reached (must be < SCAN_MARGIN)

    def __init__(self, environment: Environment, robot_radius: float, **kwargs):
        super().__init__(environment, robot_radius, **kwargs)
        self._drivable = environment.free_space.buffer(-robot_radius)
        self._waypoints = self._generate_waypoints(robot_radius)
        self._idx = 0
        self._stuck_count = 0

    # ------------------------------------------------------------------
    # Geometry helpers
    # ------------------------------------------------------------------

    def _in_scan_region(self, x: float, y: float, scan_region) -> bool:
        return not scan_region.is_empty and not Point(x, y).disjoint(scan_region)

    def _scan_segments(
        self,
        region,
        xmin: float,
        xmax: float,
        y: float,
        r: float,
    ) -> list[tuple[float, float]]:
        scan_line = LineString([(xmin - 1.0, y), (xmax + 1.0, y)])
        intersection = region.intersection(scan_line)

        if intersection.is_empty:
            return []

        segments: list[tuple[float, float]] = []
        geom_type = intersection.geom_type

        if geom_type == "LineString":
            xs = [c[0] for c in intersection.coords]
            if max(xs) - min(xs) > r:
                segments.append((min(xs), max(xs)))
        elif geom_type in ("MultiLineString", "GeometryCollection"):
            for geom in intersection.geoms:
                if geom.geom_type == "LineString" and not geom.is_empty:
                    xs = [c[0] for c in geom.coords]
                    if max(xs) - min(xs) > r:
                        segments.append((min(xs), max(xs)))
            segments.sort(key=lambda s: s[0])

        return segments

    def _horizontal_path_clear(self, x1: float, x2: float, y: float, scan_region) -> bool:
        """Return True if the horizontal path from x1 to x2 at y is unobstructed."""
        if abs(x1 - x2) < 1e-6:
            return True
        TOL = 0.05
        x_lo, x_hi = min(x1, x2), max(x1, x2)
        segs = self._scan_segments(scan_region, x_lo, x_hi, y, 0.0)
        return any(x0 <= x_lo + TOL and x1s >= x_hi - TOL for x0, x1s in segs)

    def _find_bridge_y(
        self,
        x1: float,
        x2: float,
        y: float,
        scan_region,
        stripe_width: float,
        ymin: float,
        ymax: float,
    ) -> float | None:
        """Find the nearest row (above or below y) where x1→x2 is fully passable.

        Searches both directions simultaneously and returns the closest valid bridge.
        When distances are equal, the upward direction is preferred so the robot
        detours forward (toward unvisited strips) rather than backward.
        """
        x_lo, x_hi = min(x1, x2), max(x1, x2)
        TOL = 0.05

        best: float | None = None
        best_dist = float("inf")
        EPS = 1e-9  # floating-point tie-breaker: distances within EPS are considered equal

        for sign in (+1, -1):  # up first → prefer forward direction on ties
            test_y = y + sign * stripe_width
            while ymin <= test_y <= ymax:
                dist = abs(test_y - y)
                if dist >= best_dist - EPS:
                    break  # this direction cannot meaningfully improve on what we already found
                segs = self._scan_segments(scan_region, x_lo, x_hi, test_y, 0.0)
                for x0, x1s in segs:
                    if x0 <= x_lo + TOL and x1s >= x_hi - TOL:
                        best = test_y
                        best_dist = dist
                        break
                test_y += sign * stripe_width

        return best

    # ------------------------------------------------------------------
    # Waypoint generation
    # ------------------------------------------------------------------

    def _generate_waypoints(self, r: float) -> list[tuple[float, float]]:
        drivable = self._drivable
        if drivable.is_empty:
            return []

        scan_region = drivable.buffer(-self.SCAN_MARGIN)
        if scan_region.is_empty:
            scan_region = drivable

        stripe_width = 2.0 * r * self.OVERLAP_FACTOR
        xmin, ymin, xmax, ymax = scan_region.bounds

        # Build the list of y-values to sweep. After the regular stripes, append
        # ymax as a final "top cleanup" pass when the last stripe doesn't bring
        # the robot close enough to the scan-region ceiling.
        scan_ys: list[float] = []
        y = ymin
        while y <= ymax + 1e-9:
            scan_ys.append(y)
            y += stripe_width
        if not scan_ys or ymax - scan_ys[-1] > r + 1e-6:
            scan_ys.append(ymax)

        waypoints: list[tuple[float, float]] = []
        left_to_right = True
        prev_end: tuple[float, float] | None = None

        for y in scan_ys:
            segments = self._scan_segments(scan_region, xmin, xmax, y, r)

            if segments:
                if left_to_right:
                    ordered = [(x0, x1) for x0, x1 in segments]
                else:
                    ordered = [(x1, x0) for x0, x1 in reversed(segments)]

                for x_enter, x_exit in ordered:
                    if prev_end is not None:
                        prev_x, prev_y = prev_end
                        same_row = abs(prev_y - y) < 1e-6

                        if same_row:
                            # Gap between two segments on the same row — obstacle between them.
                            # Detour via a nearby bridge row where the gap is unobstructed.
                            bridge_y = self._find_bridge_y(
                                prev_x, x_enter, y, scan_region,
                                stripe_width, ymin, ymax,
                            )
                            if bridge_y is not None:
                                for pt in [(prev_x, bridge_y), (x_enter, bridge_y)]:
                                    if self._in_scan_region(*pt, scan_region):
                                        waypoints.append(pt)
                        else:
                            # Normal row-to-row transit: arrive at (prev_x, y) vertically.
                            transit_v = (prev_x, y)
                            transit_ok = (
                                self._in_scan_region(*transit_v, scan_region)
                                and self._horizontal_path_clear(prev_x, x_enter, y, scan_region)
                            )
                            if transit_ok:
                                waypoints.append(transit_v)
                            else:
                                # Transit in a narrow/blocked corridor — approach from the
                                # side: move to (x_enter, prev_y) first, then north/south.
                                alt = (x_enter, prev_y)
                                if self._in_scan_region(*alt, scan_region):
                                    waypoints.append(alt)

                    waypoints.append((x_enter, y))
                    waypoints.append((x_exit, y))
                    prev_end = (x_exit, y)

                left_to_right = not left_to_right

        # Remove consecutive duplicates (e.g. when transit == x_enter)
        return [w for i, w in enumerate(waypoints) if i == 0 or waypoints[i - 1] != w]

    # ------------------------------------------------------------------
    # Per-step control — strict cardinal navigation
    # ------------------------------------------------------------------

    def next_action(
        self, state: RobotState, grid: CoverageGrid, env: Environment
    ) -> tuple[float, float]:
        # Advance past already-reached waypoints
        while self._idx < len(self._waypoints):
            tx, ty = self._waypoints[self._idx]
            if math.hypot(tx - state.x, ty - state.y) >= self.ARRIVAL_THRESHOLD:
                break
            self._idx += 1

        if self._idx >= len(self._waypoints):
            raise AlgorithmDone

        tx, ty = self._waypoints[self._idx]
        dx = tx - state.x
        dy = ty - state.y

        # Cardinal navigation: align Y first (N/S), then sweep X (E/W).
        # This prevents diagonal moves that clip the room boundary.
        if abs(dy) > self.Y_ALIGN_THRESHOLD:
            target_heading = math.pi / 2 if dy > 0 else -math.pi / 2
        elif abs(dx) > self.ARRIVAL_THRESHOLD:
            target_heading = 0.0 if dx > 0 else math.pi
        else:
            # Both axes aligned — waypoint done, recurse to next
            self._idx += 1
            self._stuck_count = 0
            return self.next_action(state, grid, env)

        heading_err = math.atan2(
            math.sin(target_heading - state.heading),
            math.cos(target_heading - state.heading),
        )
        # Proportional angular velocity (converges without oscillation)
        ang_vel = max(-self.TURN_SPEED, min(self.TURN_SPEED, heading_err * self.TURN_GAIN))

        # Only move forward when heading is closely aligned with the cardinal direction.
        if abs(heading_err) > self.ALIGN_THRESHOLD:
            return 0.0, ang_vel          # stop and turn in place
        return self.CRUISE_SPEED, ang_vel  # sweep with gentle heading correction

    def on_collision(
        self, state: RobotState, grid: CoverageGrid, env: Environment
    ) -> None:
        self._stuck_count += 1
        if self._stuck_count > 5:
            self._idx += 1
            self._stuck_count = 0
