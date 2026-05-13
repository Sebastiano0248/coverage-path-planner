import math
from __future__ import annotations
from dataclasses import dataclass, field

@dataclass
class RobotState:
    x: float
    y: float
    heading: float # In radians, 0 = facing right, positive counterclockwise
    speed: float = 0.0

# Defines the Robot class which encapsulates the robot's physical properties and state,
# and provides methods for controlling and updating the robot's state.
class Robot:
    MAX_LINEAR_ACCEL = 1.0 # Acceleration limit for smooth speed changes (m/s²)

    def __init__(self, radius: float, max_speed: float = 0.5):
        self.radius = radius
        self.max_speed = max_speed
        self.state = RobotState(0.0, 0.0, 0.0, 0.0)

    # Place robot at specific position and heading
    def place(self, x: float, y: float, heading: float) -> None:
        self.state = RobotState(x, y, heading, 0.0)

    # Propose a new state based on control inputs and time step, without modifying the current state.
    def step(self, linear_vel: float, angular_vel: float, dt: float) -> RobotState:
        linear_vel = max(0.0, min(linear_vel, self.max_speed))

        # Ramp speed UP (smooth start), but allow instant deceleration to avoid overshoot
        if linear_vel > self.state.speed:
            actual_linear = min(self.state.speed + self.MAX_LINEAR_ACCEL * dt, linear_vel)
        else:
            actual_linear = linear_vel
        h = self.state.heading + angular_vel * dt
        h = math.atan2(math.sin(h), math.cos(h))
        x = self.state.x + actual_linear * math.cos(h) * dt
        y = self.state.y + actual_linear * math.sin(h) * dt
        return RobotState(x, y, h, actual_linear)

    # Update the robot's state to the new state after a successful step.
    def commit(self, new_state: RobotState) -> None:
        self.state = new_state
