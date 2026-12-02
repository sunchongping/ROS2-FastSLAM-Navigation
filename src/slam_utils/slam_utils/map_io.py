import pickle
from pathlib import Path

from nav_msgs.msg import OccupancyGrid

from .types import MapMeta


def load_pickle_map(map_path: Path, frame_id: str, upsample_factor: int = 1) -> OccupancyGrid:
    """
    Load an OccupancyGrid from the pickle format produced by mapping_pkg.
    Optionally upsample the grid to increase resolution (cell size is divided by upsample_factor).
    """
    map_path = Path(map_path).expanduser().resolve()
    with map_path.open('rb') as f:
        payload = pickle.load(f)

    info = payload.get('info', {})
    data = payload.get('data', [])

    msg = OccupancyGrid()
    msg.header.frame_id = frame_id
    base_resolution = float(info.get('resolution', 0.05))
    base_width = int(info.get('width', 0))
    base_height = int(info.get('height', 0))

    factor = max(1, int(upsample_factor))
    msg.info.resolution = base_resolution / factor
    msg.info.width = base_width * factor
    msg.info.height = base_height * factor

    origin = info.get('origin', (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    msg.info.origin.position.x = float(origin[0])
    msg.info.origin.position.y = float(origin[1])
    msg.info.origin.position.z = float(origin[2])
    msg.info.origin.orientation.w = float(origin[3])
    msg.info.origin.orientation.x = float(origin[4])
    msg.info.origin.orientation.y = float(origin[5])
    msg.info.origin.orientation.z = float(origin[6])

    sanitized = [max(-1, min(100, int(val))) for val in data]

    if factor == 1:
        expected_cells = msg.info.width * msg.info.height
        if expected_cells > 0:
            if len(sanitized) < expected_cells:
                sanitized.extend([-1] * (expected_cells - len(sanitized)))
            elif len(sanitized) > expected_cells:
                sanitized = sanitized[:expected_cells]
        msg.data = sanitized
        return msg

    upsampled: list[int] = []
    for y in range(base_height):
        row = sanitized[y * base_width:(y + 1) * base_width]
        expanded_row: list[int] = []
        for val in row:
            expanded_row.extend([val] * factor)
        for _ in range(factor):
            upsampled.extend(expanded_row)

    expected_cells = msg.info.width * msg.info.height
    if len(upsampled) > expected_cells:
        upsampled = upsampled[:expected_cells]
    elif len(upsampled) < expected_cells:
        upsampled.extend([-1] * (expected_cells - len(upsampled)))

    msg.data = upsampled
    return msg


def save_pickle_map(msg: OccupancyGrid, output_path: Path):
    """
    Save an OccupancyGrid into the pickle format consumed by navigation_pkg.
    """
    output_path = Path(output_path).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    payload = {
        'info': {
            'resolution': msg.info.resolution,
            'width': msg.info.width,
            'height': msg.info.height,
            'origin': (
                msg.info.origin.position.x,
                msg.info.origin.position.y,
                msg.info.origin.position.z,
                msg.info.origin.orientation.w,
                msg.info.origin.orientation.x,
                msg.info.origin.orientation.y,
                msg.info.origin.orientation.z,
            ),
        },
        'data': list(msg.data),
    }

    with output_path.open('wb') as f:
        pickle.dump(payload, f)


def map_meta_from_msg(msg: OccupancyGrid) -> MapMeta:
    """
    Build a compact MapMeta from an OccupancyGrid message.
    """
    return MapMeta(
        resolution=float(msg.info.resolution),
        width=int(msg.info.width),
        height=int(msg.info.height),
        origin=(
            msg.info.origin.position.x,
            msg.info.origin.position.y,
            msg.info.origin.position.z,
            msg.info.origin.orientation.w,
            msg.info.origin.orientation.x,
            msg.info.origin.orientation.y,
            msg.info.origin.orientation.z,
        ),
    )


__all__ = ['load_pickle_map', 'save_pickle_map', 'map_meta_from_msg']
