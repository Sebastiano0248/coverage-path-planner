from core.environment import Environment


def check_collision(x: float, y: float, radius: float, env: Environment) -> bool:
    """Returns True if robot circle goes outside the free space (wall/obstacle penetration).
    Touching the boundary is allowed — this avoids false positives at wall-adjacent waypoints."""
    return not env.is_valid_position(x, y, radius)
