"""Shared collision geometry and cell dimensions."""

from preentend_trajectory_planner.scan_envelope import CAR_BUFFER_M, envelope_halfspaces

WALL_SIZE = (12., .12, 3.5)
RAIL_CENTER_Y = 2.
WALL_INNER_Y = RAIL_CENTER_Y + (3.15 - RAIL_CENTER_Y) / 2.
WALL_POSITIONS = tuple((0., sign * (WALL_INNER_Y + WALL_SIZE[1] / 2), WALL_SIZE[2] / 2)
                       for sign in (1, -1))
TCP_OFFSET = (.344, 0., .155)
