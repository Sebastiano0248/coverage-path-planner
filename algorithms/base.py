from __future__ import annotations
from abc import ABC, abstractmethod

from core.robot import RobotState
from core.coverage_grid import CoverageGrid
from core.environment import Environment


class AlgorithmDone(Exception):
    """Raised by an algorithm when coverage is complete."""


class BaseAlgorithm(ABC):
    name: str = ""

    def __init__(self, environment: Environment, robot_radius: float, **kwargs):
        self.environment = environment
        self.robot_radius = robot_radius

    @abstractmethod
    def next_action(
        self,
        state: RobotState,
        grid: CoverageGrid,
        env: Environment,
    ) -> tuple[float, float]:
        """Return (linear_velocity m/s, angular_velocity rad/s). Raise AlgorithmDone when done."""

    def on_collision(
        self,
        state: RobotState,
        grid: CoverageGrid,
        env: Environment,
    ) -> None:
        """Called when a proposed move would collide. Default: no-op."""
