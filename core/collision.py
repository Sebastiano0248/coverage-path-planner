from core.environment import Environment

# Defines a simple collision checking function that uses the Environment's is_valid_position method to determine
# if a robot at (x, y) with a given radius would collide with any walls or obstacles.
def check_collision(x: float, y: float, radius: float, env: Environment) -> bool:
    return not env.is_valid_position(x, y, radius)
