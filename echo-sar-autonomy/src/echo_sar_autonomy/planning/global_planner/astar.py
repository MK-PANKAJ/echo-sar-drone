"""
ECHO-SAR Autonomy — A* Global Path Planner
============================================
Computes an obstacle-avoiding path between two geographic positions
using the A* algorithm on the rescue cost map grid.

The planner operates on the 2D cost map cell grid. Each cell has a
combined traversal cost derived from:
    - Obstacle probability (impassable if > threshold)
    - Flood/hazard presence (increases cost)
    - Survivor proximity (decreases cost — attract search toward detections)
    - Search uncertainty (decreases cost — prefer unexplored areas)

Output:
    An ordered list of (lat, lon, altitude_m) waypoints forming the
    shortest safe path from start to goal, avoiding impassable cells
    and minimising total traversal cost.

Complexity: O(N log N) where N = number of passable grid cells.
"""

from __future__ import annotations

import heapq
import logging
import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from echo_sar_autonomy.costmap.rescue_costmap import RescueCostMap
from echo_sar_autonomy.planning.coverage.search_planner import Waypoint

logger = logging.getLogger(__name__)


@dataclass
class AStarConfig:
    """
    A* planner configuration.

    Attributes:
        waypoint_altitude_m: Altitude for all generated waypoints.
        waypoint_speed_ms: Speed for all generated waypoints.
        path_smoothing: If True, apply Douglas-Peucker path smoothing.
        smoothing_tolerance_cells: Smoothing tolerance in grid cells.
        diagonal_movement: If True, allow diagonal moves (8-connected grid).
        max_iterations: Maximum A* iterations before giving up.
    """

    waypoint_altitude_m: float = 30.0
    waypoint_speed_ms: float = 3.0
    path_smoothing: bool = True
    smoothing_tolerance_cells: float = 1.5
    diagonal_movement: bool = True
    max_iterations: int = 100_000


@dataclass(order=True)
class _Node:
    """A* search node."""

    f_cost: float
    g_cost: float = field(compare=False)
    row: int = field(compare=False)
    col: int = field(compare=False)
    parent: Optional["_Node"] = field(compare=False, default=None)


class AStarPlanner:
    """
    A* global path planner operating on the rescue cost map grid.

    Args:
        cost_map: Rescue cost map providing traversal costs and obstacle info.
        config: Planner configuration. If None, uses defaults.
    """

    def __init__(
        self,
        cost_map: RescueCostMap,
        config: Optional[AStarConfig] = None,
    ) -> None:
        self._cost_map = cost_map
        self._config = config or AStarConfig()

    def plan(
        self,
        start_lat: float,
        start_lon: float,
        goal_lat: float,
        goal_lon: float,
    ) -> list[Waypoint]:
        """
        Compute an obstacle-avoiding path from start to goal.

        Args:
            start_lat: Start latitude.
            start_lon: Start longitude.
            goal_lat: Goal latitude.
            goal_lon: Goal longitude.

        Returns:
            Ordered list of Waypoints. Returns a direct two-waypoint path
            if the start equals the goal or if planning fails.
        """
        start_row, start_col = self._cost_map.latlon_to_cell(start_lat, start_lon)
        goal_row, goal_col = self._cost_map.latlon_to_cell(goal_lat, goal_lon)

        if (start_row, start_col) == (goal_row, goal_col):
            return [Waypoint(latitude=goal_lat, longitude=goal_lon,
                             altitude_m=self._config.waypoint_altitude_m,
                             speed_ms=self._config.waypoint_speed_ms)]

        cell_path = self._astar(start_row, start_col, goal_row, goal_col)

        if not cell_path:
            logger.warning(
                "A* found no path from (%.6f,%.6f) to (%.6f,%.6f). "
                "Returning direct path.",
                start_lat, start_lon, goal_lat, goal_lon,
            )
            return [
                Waypoint(latitude=start_lat, longitude=start_lon,
                         altitude_m=self._config.waypoint_altitude_m,
                         speed_ms=self._config.waypoint_speed_ms),
                Waypoint(latitude=goal_lat, longitude=goal_lon,
                         altitude_m=self._config.waypoint_altitude_m,
                         speed_ms=self._config.waypoint_speed_ms),
            ]

        if self._config.path_smoothing:
            cell_path = self._smooth_path(cell_path)

        waypoints = []
        for row, col in cell_path:
            lat, lon = self._cost_map.cell_to_latlon(row, col)
            waypoints.append(Waypoint(
                latitude=lat,
                longitude=lon,
                altitude_m=self._config.waypoint_altitude_m,
                speed_ms=self._config.waypoint_speed_ms,
                acceptance_radius_m=2.0,
            ))

        logger.info("A* plan: %d waypoints from (%d,%d) to (%d,%d).",
                    len(waypoints), start_row, start_col, goal_row, goal_col)
        return waypoints

    # ------------------------------------------------------------------
    # Core A* implementation
    # ------------------------------------------------------------------

    def _astar(
        self,
        sr: int, sc: int,
        gr: int, gc: int,
    ) -> list[tuple[int, int]]:
        """Run A* on the cost map grid. Returns cell list or empty on failure."""
        cfg = self._config
        open_heap: list[_Node] = []
        visited: dict[tuple[int, int], float] = {}

        start_node = _Node(f_cost=0.0, g_cost=0.0, row=sr, col=sc)
        heapq.heappush(open_heap, start_node)
        visited[(sr, sc)] = 0.0
        iterations = 0

        while open_heap and iterations < cfg.max_iterations:
            iterations += 1
            current = heapq.heappop(open_heap)

            if current.row == gr and current.col == gc:
                return self._reconstruct_path(current)

            for dr, dc, move_cost in self._neighbors(current.row, current.col):
                nr, nc = current.row + dr, current.col + dc
                cell_cost = self._cost_map.get_cell_cost(nr, nc)

                if cell_cost is None:  # Out of bounds or impassable
                    continue

                g = current.g_cost + move_cost * (1.0 + cell_cost)
                key = (nr, nc)
                if key in visited and visited[key] <= g:
                    continue

                visited[key] = g
                h = self._heuristic(nr, nc, gr, gc)
                neighbor = _Node(f_cost=g + h, g_cost=g, row=nr, col=nc, parent=current)
                heapq.heappush(open_heap, neighbor)

        logger.warning("A* exhausted %d iterations without finding a path.", iterations)
        return []

    def _neighbors(
        self, row: int, col: int
    ) -> list[tuple[int, int, float]]:
        """Return valid neighbor directions and move costs."""
        dirs = [
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        ]
        if self._config.diagonal_movement:
            dirs += [
                (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414),
            ]
        return dirs

    @staticmethod
    def _heuristic(r: int, c: int, gr: int, gc: int) -> float:
        """Octile distance heuristic (admissible for 8-connected grid)."""
        dx, dy = abs(r - gr), abs(c - gc)
        return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)

    @staticmethod
    def _reconstruct_path(node: _Node) -> list[tuple[int, int]]:
        """Walk parent pointers to reconstruct the path."""
        path: list[tuple[int, int]] = []
        current: Optional[_Node] = node
        while current is not None:
            path.append((current.row, current.col))
            current = current.parent
        return list(reversed(path))

    def _smooth_path(
        self, path: list[tuple[int, int]]
    ) -> list[tuple[int, int]]:
        """
        Douglas-Peucker path simplification.
        Removes intermediate waypoints on near-straight segments.
        """
        if len(path) <= 2:
            return path

        tol = self._config.smoothing_tolerance_cells

        def dp(pts: list[tuple[int, int]]) -> list[tuple[int, int]]:
            if len(pts) < 3:
                return pts
            start, end = pts[0], pts[-1]
            max_dist, max_idx = 0.0, 0
            for i in range(1, len(pts) - 1):
                d = self._point_to_line_dist(pts[i], start, end)
                if d > max_dist:
                    max_dist, max_idx = d, i
            if max_dist > tol:
                left = dp(pts[:max_idx + 1])
                right = dp(pts[max_idx:])
                return left[:-1] + right
            return [start, end]

        return dp(path)

    @staticmethod
    def _point_to_line_dist(
        p: tuple[int, int],
        a: tuple[int, int],
        b: tuple[int, int],
    ) -> float:
        """Perpendicular distance from point p to line segment a-b."""
        ar, ac = a
        br, bc = b
        pr, pc = p
        dx, dy = br - ar, bc - ac
        if dx == dy == 0:
            return math.sqrt((pr - ar) ** 2 + (pc - ac) ** 2)
        t = ((pr - ar) * dx + (pc - ac) * dy) / (dx * dx + dy * dy)
        t = max(0.0, min(1.0, t))
        return math.sqrt((pr - ar - t * dx) ** 2 + (pc - ac - t * dy) ** 2)
