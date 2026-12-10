"""
ECHO-SAR Autonomy — Rescue Cost Map
=====================================
A 2D grid cost map used by the A* global path planner and coverage planner.

Cells encode traversal cost on a [0.0, 1.0] scale:
    0.0 = fully free, cheapest to traverse
    0.5 = moderate risk (flood / soft hazard)
    1.0 = threshold for impassable (obstacle)
    None = impassable (hard obstacle or out-of-bounds)

The cost map is updated in real-time from:
    - LiDAR obstacle clusters → mark high-cost cells
    - Flood detection events → moderate cost
    - Fire/hazard detection → high cost
    - Survivor detection → NEGATIVE cost (attraction, so planner routes nearby)
    - Searched cells → track coverage for replanning

Design:
    - Fixed-resolution grid centred on home position
    - Cells indexed by (row, col) where (0,0) = top-left corner
    - All geographic lookups use haversine projection for accuracy

The cost map is consumed by:
    - AStarPlanner (global path planning)
    - CoveragePlanner (uncertainty / unsearched sector selection)
    - MissionManager (route selection around known hazards)
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

logger = logging.getLogger(__name__)

# Cost thresholds
OBSTACLE_COST_THRESHOLD = 0.85   # Cells above this are treated as impassable by A*
FLOOD_COST = 0.45
FIRE_COST = 0.75
SURVIVOR_ATTRACTION = -0.3       # Negative cost: routes towards survivors
SEARCHED_MARKER = 0.05           # Low positive: marks searched cells


@dataclass
class RescueCostMapConfig:
    """
    Configuration for the rescue cost map.

    Attributes:
        resolution_m: Cell size in meters.
        width_cells: Number of cells in the East-West direction.
        height_cells: Number of cells in the North-South direction.
        obstacle_inflation_radius_m: Inflate obstacles by this radius for safety margin.
    """

    resolution_m: float = 2.0
    width_cells: int = 500
    height_cells: int = 500
    obstacle_inflation_radius_m: float = 2.5


class RescueCostMap:
    """
    2D grid cost map for A* path planning.

    Args:
        config: Cost map configuration.
        origin_lat: Latitude of the map origin (centre).
        origin_lon: Longitude of the map origin (centre).
    """

    def __init__(
        self,
        config: Optional[RescueCostMapConfig] = None,
        origin_lat: float = 0.0,
        origin_lon: float = 0.0,
    ) -> None:
        self._config = config or RescueCostMapConfig()
        self._origin_lat = origin_lat
        self._origin_lon = origin_lon
        cfg = self._config

        # Primary cost grid: float32, shape (height, width)
        self._grid = np.zeros(
            (cfg.height_cells, cfg.width_cells), dtype=np.float32
        )

        # Obstacle boolean mask (separate from cost for quick lookup)
        self._obstacle_mask = np.zeros(
            (cfg.height_cells, cfg.width_cells), dtype=bool
        )

        logger.info(
            "RescueCostMap: %dx%d cells, %.1fm resolution, origin=(%.6f,%.6f)",
            cfg.width_cells, cfg.height_cells, cfg.resolution_m,
            origin_lat, origin_lon,
        )

    # ------------------------------------------------------------------
    # A* interface
    # ------------------------------------------------------------------

    def get_cell_cost(self, row: int, col: int) -> Optional[float]:
        """
        Return traversal cost for a cell, or None if impassable / OOB.

        Called by AStarPlanner for every neighbor evaluation.
        """
        cfg = self._config
        if row < 0 or row >= cfg.height_cells or col < 0 or col >= cfg.width_cells:
            return None  # Out of bounds → impassable
        if self._obstacle_mask[row, col]:
            return None  # Hard obstacle → impassable
        cost = float(self._grid[row, col])
        if cost >= OBSTACLE_COST_THRESHOLD:
            return None  # Soft obstacle above threshold → impassable
        return max(0.0, cost)

    # ------------------------------------------------------------------
    # Coordinate conversion
    # ------------------------------------------------------------------

    def latlon_to_cell(self, lat: float, lon: float) -> tuple[int, int]:
        """Convert geographic position to (row, col) grid indices."""
        cfg = self._config
        R = 6_371_000.0
        north_m = math.radians(lat - self._origin_lat) * R
        east_m = math.radians(lon - self._origin_lon) * R * math.cos(math.radians(self._origin_lat))

        col = int(east_m / cfg.resolution_m) + cfg.width_cells // 2
        row = int(-north_m / cfg.resolution_m) + cfg.height_cells // 2  # Row 0 = north

        return (
            max(0, min(cfg.height_cells - 1, row)),
            max(0, min(cfg.width_cells - 1, col)),
        )

    def cell_to_latlon(self, row: int, col: int) -> tuple[float, float]:
        """Convert (row, col) grid indices to geographic position."""
        cfg = self._config
        R = 6_371_000.0
        east_m = (col - cfg.width_cells // 2) * cfg.resolution_m
        north_m = -(row - cfg.height_cells // 2) * cfg.resolution_m

        lat = self._origin_lat + math.degrees(north_m / R)
        lon = self._origin_lon + math.degrees(east_m / (R * math.cos(math.radians(self._origin_lat))))
        return lat, lon

    # ------------------------------------------------------------------
    # Map update methods
    # ------------------------------------------------------------------

    def mark_obstacle(self, lat: float, lon: float, radius_m: float = 0.0) -> None:
        """Mark a geographic position (and optional radius) as impassable obstacle."""
        row, col = self.latlon_to_cell(lat, lon)
        cfg = self._config
        inflation = max(radius_m, cfg.obstacle_inflation_radius_m)
        radius_cells = int(math.ceil(inflation / cfg.resolution_m))

        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if dr ** 2 + dc ** 2 <= radius_cells ** 2:
                    r, c = row + dr, col + dc
                    if 0 <= r < cfg.height_cells and 0 <= c < cfg.width_cells:
                        self._obstacle_mask[r, c] = True
                        self._grid[r, c] = 1.0

    def mark_flood(self, lat: float, lon: float, radius_m: float) -> None:
        """Mark a flood region with elevated traversal cost."""
        self._update_radius(lat, lon, radius_m, FLOOD_COST, additive=False)

    def mark_hazard(self, lat: float, lon: float, radius_m: float, severity: float = 1.0) -> None:
        """Mark a hazard (fire/smoke) region. High severity → near-obstacle cost."""
        cost = FIRE_COST * severity
        self._update_radius(lat, lon, radius_m, cost, additive=False)

    def update_survivor_value(
        self, row: int, col: int, radius_cells: int = 1, confidence: float = 1.0
    ) -> None:
        """
        Update rescue cost map around survivor location with attraction.
        Higher confidence produces stronger negative cost attraction.
        """
        cfg = self._config
        attraction = SURVIVOR_ATTRACTION * max(0.1, min(1.0, confidence))
        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if dr ** 2 + dc ** 2 <= radius_cells ** 2:
                    r, c = row + dr, col + dc
                    if 0 <= r < cfg.height_cells and 0 <= c < cfg.width_cells:
                        self._grid[r, c] = min(self._grid[r, c], attraction)

    def mark_survivor(self, lat: float, lon: float) -> None:
        """
        Mark a survivor detection position.
        Routes A* towards this point (negative cost attraction).
        """
        row, col = self.latlon_to_cell(lat, lon)
        self.update_survivor_value(row, col, radius_cells=1, confidence=1.0)

    def clear_obstacle(self, row: int, col: int) -> None:
        """Clear a specific cell's obstacle flag (for dynamic maps)."""
        cfg = self._config
        if 0 <= row < cfg.height_cells and 0 <= col < cfg.width_cells:
            self._obstacle_mask[row, col] = False
            self._grid[row, col] = 0.0

    # ------------------------------------------------------------------
    # Query methods
    # ------------------------------------------------------------------

    def get_grid_snapshot(self) -> np.ndarray:
        """Return a copy of the cost grid for visualisation or logging."""
        return self._grid.copy()

    def coverage_fraction_searched(self, search_lat: float, search_lon: float, radius_m: float) -> float:
        """Return fraction of cells within radius that are marked searched."""
        row, col = self.latlon_to_cell(search_lat, search_lon)
        cfg = self._config
        radius_cells = int(radius_m / cfg.resolution_m)
        searched = 0
        total = 0
        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if dr ** 2 + dc ** 2 <= radius_cells ** 2:
                    r, c = row + dr, col + dc
                    if 0 <= r < cfg.height_cells and 0 <= c < cfg.width_cells:
                        total += 1
                        if self._grid[r, c] <= SEARCHED_MARKER + 0.01:
                            searched += 1
        return searched / max(1, total)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _update_radius(
        self, lat: float, lon: float, radius_m: float, cost: float, additive: bool = False
    ) -> None:
        row, col = self.latlon_to_cell(lat, lon)
        cfg = self._config
        radius_cells = int(math.ceil(radius_m / cfg.resolution_m))
        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if dr ** 2 + dc ** 2 <= radius_cells ** 2:
                    r, c = row + dr, col + dc
                    if 0 <= r < cfg.height_cells and 0 <= c < cfg.width_cells:
                        if additive:
                            self._grid[r, c] = min(1.0, self._grid[r, c] + cost)
                        else:
                            self._grid[r, c] = max(self._grid[r, c], cost)
