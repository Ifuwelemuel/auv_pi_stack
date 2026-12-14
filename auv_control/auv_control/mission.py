"""Mission file loading and validation."""
import yaml


def load_mission(path):
    """Parse and validate a mission file"""
    with open(path) as f:
        m = yaml.safe_load(f)['mission']
    if m.get('frame') not in ('local', 'global'):
        raise ValueError(f"mission 'frame' must be 'local' or 'global', "
                         f"got {m.get('frame')!r}")
    wps = [tuple(float(v) for v in w) for w in m['waypoints']]
    if not wps or any(len(w) != 2 for w in wps):
        raise ValueError('waypoints must be a non-empty list of [a, b] pairs')
    # The geofence comes in one of two forms:
    #   corners: [[lat, lon], ...]  a shape fixed to the ground (the lake
    #            edge), plus margin_m. It does not move with the start point.
    #   east_min / east_max / north_min / north_max: a box in metres measured
    #            from the first GPS fix, so it moves with the start point.
    g = m['geofence']
    fence = None
    fence_corners = None
    if 'corners' in g:
        fence_corners = []
        for corner in g['corners']:
            if len(corner) != 2:
                raise ValueError('each geofence corner must be [latitude, longitude]')
            fence_corners.append((float(corner[0]), float(corner[1])))
        if len(fence_corners) < 3:
            raise ValueError('geofence corners: at least 3 are needed')
    else:
        fence = (float(g['east_min']), float(g['east_max']),
                 float(g['north_min']), float(g['north_max']))
        if not (fence[0] < fence[1] and fence[2] < fence[3]):
            raise ValueError('geofence min must be < max')
    mission = {
        'frame': m['frame'], 'waypoints': wps,
        'accept': float(m['acceptance_radius_m']),
        'timeout': float(m['mission_timeout_s']),
        'fence': fence,
        'fence_corners': fence_corners,
        'fence_margin': float(g.get('margin_m', 3.0)),
        'cruise': float(m.get('cruise_thrust', 0.3)),
        'lookahead': float(m.get('lookahead_m', 5.0)),
        'depth': float(m.get('depth_m', 0.0)),
    }
    if mission['fence_margin'] < 0.0:
        raise ValueError('geofence margin_m must be 0 or more')
    if not 0.0 <= mission['cruise'] <= 1.0:
        raise ValueError('cruise_thrust must be in [0, 1]')
    return mission
