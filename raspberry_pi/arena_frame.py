"""Coordinate conversion between rulebook and right-handed internal frames."""
ARENA_HEIGHT_M = 5.0


def rulebook_to_internal(x, y_rulebook, arena_height_m=ARENA_HEIGHT_M):
    """Convert rulebook (+X, Y down) coordinates to robot (+X, +Y left)."""
    return float(x), float(arena_height_m) - float(y_rulebook)


def internal_to_rulebook(x, y_internal, arena_height_m=ARENA_HEIGHT_M):
    """Convert right-handed internal coordinates to rulebook coordinates."""
    return float(x), float(arena_height_m) - float(y_internal)


def heading_rulebook_to_internal(heading_clockwise_rad):
    """Convert clockwise-from-+X diagram heading to counter-clockwise yaw."""
    return -float(heading_clockwise_rad)


def heading_internal_to_rulebook(yaw_rad):
    return -float(yaw_rad)
