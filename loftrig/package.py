# SPDX-License-Identifier: GPL-3.0-or-later
"""Vehicle package (hard points), the way a car programme starts: wheels, occupant and structure points first,
then the surfaces. The hard points drive the roofline, the loft rows, the zones and the panel cut lines; the H-point is a
reference marker only.

Axes: the car's nose points to -Y. Fore-aft hard points ('x' in industry terms) are measured in metres REARWARDS
from the front axle centre line; heights are metres above the ground; rakes are degrees from vertical."""
import math

FIELDS = [
    # key, label, description, min, max
    ('wheelbase', "Wheelbase", "Front axle to rear axle", 1.8, 4.0),
    ('track_f', "Front track", "Front wheel centre to centre", 1.2, 2.0),
    ('track_r', "Rear track", "Rear wheel centre to centre", 1.2, 2.0),
    ('tyre_r', "Tyre radius", "Static loaded tyre radius", 0.25, 0.5),
    ('overhang_f', "Front overhang", "Front axle to the nose", 0.5, 1.4),
    ('overhang_r', "Rear overhang", "Rear axle to the tail", 0.5, 1.4),
    ('clearance', "Ground clearance", "Underbody height", 0.06, 0.35),
    ('hpoint_x', "H-point X", "Driver hip point, rearwards from the front axle. Reference marker only: it does not change the body", 0.6, 2.6),
    ('hpoint_z', "H-point Z", "Driver hip point height above the ground. Reference marker only: it does not change the body", 0.25, 1.1),
    ('cowl_z', "Cowl height", "Cowl point (windscreen base) height", 0.6, 1.5),
    ('dash_to_axle', "Dash-to-axle", "Front axle to the cowl point (windscreen base)", 0.0, 1.4),
    ('belt', "Beltline", "Beltline (side glass base) height", 0.6, 1.4),
    ('roof_h', "Roof height", "Highest roof point above the ground", 1.0, 2.1),
    ('ws_rake', "Windscreen rake", "Windscreen angle from vertical (degrees)", 20.0, 75.0),
    ('bl_rake', "Backlight rake", "Rear glass angle from vertical (degrees)", 5.0, 82.0),
    ('b_pillar', "B-pillar", "B-pillar centre, rearwards from the front axle", 0.6, 3.0),
    ('c_pillar', "C-pillar", "C-pillar base (rear door shut / backlight base on saloons and coupes)", 1.0, 4.2),
    ('d_pillar', "D-pillar", "D-pillar base (estate / SUV backlight base); 0 = no D-pillar", 0.0, 4.4),
    ('tumblehome', "Tumblehome", "Side glass lean-in from vertical (degrees)", 0.0, 40.0),
]
KEYS = [f[0] for f in FIELDS]

# Shape constants that are not hard points (nose and tail curvature, how far the header and roof rear drop, pillar widths).
SHAPE = {
    'SALOON': dict(length=4.70, width=1.84, nose=[(0.0, 0.52), (0.012, 0.74), (0.05, 0.86)], hdrop=0.04, crown=0.282, rdrop=0.02,
                   deck_up=0.09, tail=[(0.188, 0.97), (0.0, 0.72), (-0.0188, 0.55)], spoiler=None, rw_trim=0.0,
                   pillar_w=dict(a=0.10, b=0.10, c=0.12, d=0.12), doors=4),
    'SPORTS': dict(length=4.40, width=1.90, nose=[(0.0, 0.42), (0.012, 0.62), (0.05, 0.72)], hdrop=0.03, crown=0.264, rdrop=0.04,
                   deck_up=0.12, tail=[(0.066, 0.88), (0.0, 0.66), (-0.0176, 0.48)], spoiler=None, rw_trim=0.0,
                   pillar_w=dict(a=0.10, b=0.10, c=0.12, d=0.12), doors=2),
    'SUV': dict(length=4.75, width=1.93, nose=[(0.0, 0.66), (0.012, 0.92), (0.05, 1.04)], hdrop=0.07, crown=0.285, rdrop=0.02,
                deck_up=0.08, tail=[(0.0, 0.95), (-0.019, 0.70)], spoiler=(0.975, 1.62), rw_trim=0.0475,
                pillar_w=dict(a=0.10, b=0.10, c=0.12, d=0.14), doors=4),
}

DEFAULTS = {
    'SALOON': dict(wheelbase=2.80, track_f=1.58, track_r=1.58, tyre_r=0.33, overhang_f=0.92, overhang_r=0.98, clearance=0.15,
                   hpoint_x=1.30, hpoint_z=0.50, cowl_z=0.93, dash_to_axle=0.349, belt=0.90, roof_h=1.45,
                   ws_rake=math.degrees(math.atan2(0.658, 0.48)), bl_rake=math.degrees(math.atan2(0.611, 0.44)), b_pillar=1.50, c_pillar=2.793, d_pillar=0.0, tumblehome=10.0),
    'SPORTS': dict(wheelbase=2.55, track_f=1.62, track_r=1.62, tyre_r=0.33, overhang_f=0.95, overhang_r=0.90, clearance=0.11,
                   hpoint_x=1.50, hpoint_z=0.36, cowl_z=0.80, dash_to_axle=0.634, belt=0.80, roof_h=1.22,
                   ws_rake=math.degrees(math.atan2(0.616, 0.39)), bl_rake=math.degrees(math.atan2(1.144, 0.26)), b_pillar=1.62, c_pillar=3.01, d_pillar=0.0, tumblehome=12.0),
    'SUV': dict(wheelbase=2.85, track_f=1.65, track_r=1.65, tyre_r=0.38, overhang_f=0.90, overhang_r=1.00, clearance=0.21,
                hpoint_x=1.05, hpoint_z=0.72, cowl_z=1.10, dash_to_axle=0.24, belt=1.12, roof_h=1.75,
                ws_rake=math.degrees(math.atan2(0.57, 0.58)), bl_rake=math.degrees(math.atan2(0.30875, 0.53)), b_pillar=1.40, c_pillar=2.45, d_pillar=3.82625, tumblehome=7.0),
}
CABIN_TOP0 = {'SALOON': 0.62, 'SPORTS': 0.55, 'SUV': 0.80}


def defaults(preset):
    return dict(DEFAULTS.get(preset, DEFAULTS['SALOON']))


def merged(preset, pkg=None):
    d = defaults(preset)
    for k, v in (pkg or {}).items():
        if k in d:
            d[k] = float(v)
    return d


def _cabin_top(preset, k):
    S = SHAPE[preset]
    H = k['roof_h'] - k['clearance']
    return max(0.2, min(0.95, 2 * (0.47 - math.tan(math.radians(k['tumblehome'])) * 0.45 * H / S['width'])))   # 0.8 sections only


def tumble_from_cabin(preset, k, ct):
    S = SHAPE[preset]
    H = k['roof_h'] - k['clearance']
    return math.degrees(math.atan((0.47 - ct / 2) * S['width'] / (0.45 * H)))


def points(preset, pkg=None):
    """Named hard points in body coordinates (x across, y fore-aft with the nose at -Y, z up) - right side for the pillars."""
    k = merged(preset, pkg)
    S = SHAPE[preset]
    L = k['overhang_f'] + k['wheelbase'] + k['overhang_r']
    y0 = -L / 2
    yf = y0 + k['overhang_f']
    yr = yf + k['wheelbase']
    cowl = (yf + k['dash_to_axle'], k['cowl_z'])
    hz = k['roof_h'] - S['hdrop']
    header = (cowl[0] + (hz - cowl[1]) * math.tan(math.radians(k['ws_rake'])), hz)
    crown = (header[0] + S['crown'], k['roof_h'])
    back_base = k['d_pillar'] if k['d_pillar'] > 0 else k['c_pillar']
    deck = (yf + back_base, k['belt'] + S['deck_up'])
    rz = k['roof_h'] - S['rdrop']
    rear_roof = (deck[0] - (rz - deck[1]) * math.tan(math.radians(k['bl_rake'])), rz)
    return dict(L=L, y0=y0, y1=y0 + L, yf=yf, yr=yr, cowl=cowl, header=header, crown=crown, rear_roof=rear_roof, deck=deck,
                hpoint=(yf + k['hpoint_x'], k['hpoint_z']), b=yf + k['b_pillar'], c=yf + k['c_pillar'],
                d=(yf + k['d_pillar']) if k['d_pillar'] > 0 else None, belt=k['belt'], k=k, S=S)


def car_params(preset, pkg=None):
    """CAR preset parameters (the dict templates.car_views uses) generated from the package."""
    H = points(preset, pkg)
    k, S, L, y0 = H['k'], H['S'], H['L'], H['y0']
    u = lambda y: (y - y0) / L
    dz_cowl = k['cowl_z'] - DEFAULTS[preset]['cowl_z']
    nose = [(f, z + (0.5 * dz_cowl if i == 2 else 0.0)) for i, (f, z) in enumerate(S['nose'])]
    dz_deck = H['deck'][1] - (DEFAULTS[preset]['belt'] + S['deck_up'])
    roof = nose + [(u(H['cowl'][0]), H['cowl'][1]), (u(H['header'][0]), H['header'][1]), (u(H['crown'][0]), H['crown'][1]),
                   (u(H['rear_roof'][0]), H['rear_roof'][1])]
    if S['spoiler']:
        roof.append((S['spoiler'][0] + (u(H['deck'][0]) - 0.995), S['spoiler'][1] + (k['roof_h'] - DEFAULTS[preset]['roof_h'])))
    roof.append((u(H['deck'][0]), H['deck'][1]))
    for dist, z in S['tail']:
        roof.append((1.0 - dist / L * (L / S['length']) if dist else 1.0 - dist / L, z + dz_deck))
    roof = [(f, z) for f, z in roof]
    roof.sort(key=lambda p: p[0])
    return dict(length=L, width=S['width'], height=k['roof_h'], wheelbase=k['wheelbase'], front_overhang=k['overhang_f'],
                track=k['track_f'], track_f=k['track_f'], track_r=k['track_r'], tyre_r=k['tyre_r'], clearance=k['clearance'],
                belt=k['belt'], cabin_top=_cabin_top(preset, k), roof=roof, tumblehome_deg=k['tumblehome'])


def zone_params(preset, pkg=None, fender=None):
    """Zone u-ranges from the hard points: windscreen = cowl..header, backlight = rear roof..deck,
    DLO (side glass) = A-pillar rear face..rear pillar front face, minus the B- (and C-) pillar bands."""
    H = points(preset, pkg)
    S, L, y0 = H['S'], H['L'], H['y0']
    u = lambda y: (y - y0) / L
    pw = S['pillar_w']
    dlo0 = H['header'][0] + pw['a'] / 2
    rear_w = pw['d'] if H['d'] else pw['c']
    dlo1 = H['rear_roof'][0] - rear_w / 2
    bands = [(u(H['b'] - pw['b'] / 2), u(H['b'] + pw['b'] / 2))]
    if H['d']:
        bands.append((u(H['c'] - pw['c'] / 2), u(H['c'] + pw['c'] / 2)))
    return dict(windshield=(u(H['cowl'][0]), u(H['header'][0])), rear_window=(u(H['rear_roof'][0]), u(H['deck'][0]) - (0.01 if preset == 'SUV' else 0.0)),
                side_glass=(u(dlo0), u(dlo1)), pillar_bands=bands)


def door_cuts(preset, pkg=None, fender=0.22, doors=None):
    """Door shut lines (y): front door leading edge at the A-pillar base (kept clear of the front arch), B-pillar centre,
    rear door trailing edge at the C-pillar (kept clear of the rear arch). Two-door cars have one long door A..B."""
    H = points(preset, pkg)
    k = H['k']
    clear_f = H['yf'] + k['tyre_r'] + fender + 0.05
    clear_r = H['yr'] - k['tyre_r'] - fender - 0.05
    front = max(H['cowl'][0], clear_f)
    doors = int(doors or H['S']['doors'])
    if doors == 2:
        return dict(front=front, b=H['b'], rear=None)
    return dict(front=front, b=H['b'], rear=min(H['c'], clear_r))


def hard_ys(preset, pkg=None, fender=0.22, doors=None):
    """Every hard-point y that gets its own loft row."""
    H = points(preset, pkg)
    d = door_cuts(preset, pkg, fender, doors)
    ys = [d['front'], d['b']] + ([d['rear']] if d['rear'] else [])
    return sorted(ys)


def markers(preset, pkg=None):
    """Hard-point markers (name -> (x, y, z)) for the overlay and the boards."""
    H = points(preset, pkg)
    k = H['k']
    W = H['S']['width']
    x = W / 2
    out = {'front_axle': (x, H['yf'], k['tyre_r']), 'rear_axle': (x, H['yr'], k['tyre_r']),
           'h_point': (0.37, H['hpoint'][0], H['hpoint'][1]), 'cowl': (0.0, H['cowl'][0], H['cowl'][1]),
           'header': (0.0, H['header'][0], H['header'][1]), 'rear_roof': (0.0, H['rear_roof'][0], H['rear_roof'][1]),
           'deck': (0.0, H['deck'][0], H['deck'][1]), 'b_pillar': (x, H['b'], k['belt']), 'c_pillar': (x, H['c'], k['belt']),
           'nose': (0.0, H['y0'], k['clearance']), 'tail': (0.0, H['y1'], k['clearance'])}
    if H['d']:
        out['d_pillar'] = (x, H['d'], k['belt'])
    return out
