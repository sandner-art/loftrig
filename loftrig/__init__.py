# SPDX-License-Identifier: GPL-3.0-or-later
"""Loftrig 0.19.0 - spine + stations lofts, templates, form from views and quad-clean joins."""
import json
import math
import bpy
import bmesh
from mathutils import Vector
from bpy.props import (BoolProperty, CollectionProperty, EnumProperty, FloatProperty, IntProperty, PointerProperty,
                       StringProperty)
from . import profiles as PR, loft as LF, templates as TP, threeview as TV, join as JN, quality as QC
from .spine import catmull
from . import overlay as OV, keep as KP, edits as ED, linerig as LG

_busy = set()


# --------------------------------------------------------------------------- object -> points
def object_points(ob, mw=None):
    """Ordered world-space points (or in the space of the matrix mw) of a curve, mesh (edge loop or face boundary) or Grease Pencil object.
    Returns (points, closed)."""
    mw = ob.matrix_world if mw is None else mw
    if ob.type == 'GREASEPENCIL':
        for layer in ob.data.layers:
            fr = layer.current_frame() if hasattr(layer, 'current_frame') else None
            fr = fr or (layer.frames[0] if len(layer.frames) else None)
            if fr and len(fr.drawing.strokes):
                s = fr.drawing.strokes[0]
                return [mw @ Vector(p.position) for p in s.points], True
        raise ValueError("Grease Pencil object has no strokes")
    if ob.type == 'CURVE':
        sp = ob.data.splines[0]
        closed = sp.use_cyclic_u
        if sp.type == 'BEZIER':
            bp = list(sp.bezier_points)
            segs = len(bp) if closed else len(bp) - 1
            out = []
            res = max(4, sp.resolution_u)
            for k in range(segs):
                a, b = bp[k], bp[(k + 1) % len(bp)]
                p0, p1, p2, p3 = a.co, a.handle_right, b.handle_left, b.co
                for s in range(res):
                    t = s / res
                    out.append(mw @ ((1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * p1 + 3 * (1 - t) * t * t * p2 + t ** 3 * p3))
            if not closed:
                out.append(mw @ bp[-1].co)
            return out, closed
        if sp.type == 'POLY':
            return [mw @ Vector(p.co[:3]) for p in sp.points], closed
        dg = bpy.context.evaluated_depsgraph_get()
        ev = ob.evaluated_get(dg)
        me = ev.to_mesh()
        pts = _walk_edges([v.co.copy() for v in me.vertices], [tuple(e.vertices) for e in me.edges])
        ev.to_mesh_clear()
        return [mw @ p for p in pts[0]], pts[1]
    if ob.type == 'MESH':
        me = ob.data
        if len(me.polygons):
            cnt = {}
            for p in me.polygons:
                for ek in p.edge_keys:
                    cnt[ek] = cnt.get(ek, 0) + 1
            edges = [k for k, c in cnt.items() if c == 1]
        else:
            edges = [tuple(e.vertices) for e in me.edges]
        pts, closed = _walk_edges([v.co.copy() for v in me.vertices], edges)
        return [mw @ p for p in pts], closed
    raise ValueError(f"{ob.name}: use a curve, mesh or Grease Pencil object")


def _walk_edges(co, edges):
    adj = {}
    for a, b in edges:
        adj.setdefault(a, []).append(b)
        adj.setdefault(b, []).append(a)
    if not adj:
        raise ValueError("No edges to follow")
    ends = [v for v, n in adj.items() if len(n) == 1]
    start = ends[0] if ends else next(iter(adj))
    order, prev, cur = [start], None, start
    while True:
        nxt = [n for n in adj[cur] if n != prev and n not in order[-2:]]
        nxt = [n for n in nxt if n != start or len(order) < 3]
        if not nxt or nxt[0] == start:
            break
        prev, cur = cur, nxt[0]
        if cur in order:
            break
        order.append(cur)
    return [co[i] for i in order], not ends


def spine_matrix(ob, x):
    """Transform from the spine object's data to the rig's local space. Read from the parent relation when there is one, so
    it is right even before the scene's matrices are updated."""
    if x.parent == ob and x.parent_type == 'OBJECT' and not x.constraints:
        return x.matrix_parent_inverse @ x.matrix_basis
    return ob.matrix_world.inverted() @ x.matrix_world


def spine_points(ob):
    """The rig's spine points in the rig's local space."""
    return object_points(ob.loftrig.spine, spine_matrix(ob, ob.loftrig.spine))[0]


def to2d(pts, axes):
    return [(p[axes[0]], p[axes[1]]) for p in pts]


def profile_from_object(ob):
    pts, closed = object_points(ob)
    c = sum(pts, Vector()) / len(pts)
    var = [sum((p[k] - c[k]) ** 2 for p in pts) for k in range(3)]
    normal = min(range(3), key=lambda k: var[k])
    axes = {0: (1, 2), 1: (0, 2), 2: (0, 1)}[normal]
    return to2d([p - c for p in pts], axes), closed


# --------------------------------------------------------------------------- rig properties
def _rebuild_cb(self, context):
    ob = self.id_data
    if isinstance(ob, bpy.types.Object) and ob.mode == 'EDIT':
        ob.loftrig.message = "Rebuild deferred: the rig is in Edit Mode (click Rebuild Rig, or leave Edit Mode and change a value)"
        return
    if isinstance(ob, bpy.types.Object) and ob.loftrig.live:
        try:
            rebuild(ob)
        except Exception as e:                       # keep the UI responsive; report on the rig
            ob.loftrig.status = 'RED'
            ob.loftrig.message = str(e)[:200]


def _station_active_cb(self, context):
    wm = getattr(bpy.context, 'window_manager', None)
    for w in (wm.windows if wm else []):
        for a in w.screen.areas:
            if a.type == 'VIEW_3D':
                a.tag_redraw()


class LR_Source(bpy.types.PropertyGroup):
    """0.18: a source rig of a joined body, by reference (the property's name is the rig's name when it was joined)."""
    ob: PointerProperty(type=bpy.types.Object)


class LR_Station(bpy.types.PropertyGroup):
    sid: IntProperty(default=0, options={'HIDDEN'}, description="Which generated station this is (index + 1); -1 = added by hand, 0 = unknown")
    t: FloatProperty(name="Position", min=0.0, max=1.0, update=_rebuild_cb,
                     description="Station position along the spine: 0 = spine start (nose), 1 = spine end (tail)")
    sx: FloatProperty(name="Width", default=1.0, min=0.001, update=_rebuild_cb,
                      description="Section width at this station (scale of the profile across the spine, side to side)")
    sy: FloatProperty(name="Height", default=1.0, min=0.001, update=_rebuild_cb,
                      description="Section height at this station (scale of the profile along the section's up axis)")
    twist: FloatProperty(name="Twist", default=0.0, update=_rebuild_cb,
                         description="Section roll in degrees around the spine. Ignored on mirror-symmetric rigs (Mirror section on), which keep loops aligned")
    ox: FloatProperty(name="Offset X", default=0.0, update=_rebuild_cb,
                      description="Sideways shift of the section from the spine (m). Ignored on mirror-symmetric rigs")
    oy: FloatProperty(name="Offset Y", default=0.0, update=_rebuild_cb,
                      description="Up / down shift of the section from the spine (m), e.g. a drooping nose or rising tail")
    shape: StringProperty(name="Shape offsets", default='', update=_rebuild_cb,
                          description="Per-vertex shape offsets of this station (radial factor per ring vertex, JSON), written by Sync Stations from Mesh in shape mode")
    blend: FloatProperty(name="Blend A-B", default=0.0, min=0.0, max=1.0, update=_rebuild_cb,
                         description="Profile blend at this station: 0 = Profile A only, 1 = Profile B only, between = a mix of the two section shapes")


CAPS = [('DOME', "Dome", "Rounded quad-grid cap"), ('FLAT', "Flat", "Flat quad-grid cap"), ('OPEN', "Open", "No cap")]


class LR_Props(bpy.types.PropertyGroup):
    is_rig: BoolProperty(default=False)
    sources: CollectionProperty(type=LR_Source)
    result: PointerProperty(type=bpy.types.Object, description="Joined body made from this rig")
    live: BoolProperty(name="Live rebuild", default=True, description="Rebuild the mesh whenever a station, the spine or a profile changes (deferred while the rig is in Edit Mode)")
    spine: PointerProperty(name="Spine", type=bpy.types.Object, update=_rebuild_cb, description="Curve (or mesh edge chain) the sections follow; Select Spine edits it")
    profile_a: PointerProperty(name="Profile A", type=bpy.types.Object, update=_rebuild_cb,
                               description="Curve or mesh profile (empty: template's built-in profile)")
    profile_b: PointerProperty(name="Profile B", type=bpy.types.Object, update=_rebuild_cb,
                               description="Second section shape; each station's Blend A-B mixes Profile A (0) and Profile B (1)")
    points: IntProperty(name="Points", default=32, min=8, max=256, step=2, update=_rebuild_cb,
                        description="Vertices per station ring (made even; the same count at every station, vertex 0 on the top centreline)")
    segments: IntProperty(name="Segments", default=4, min=0, max=64, update=_rebuild_cb,
                          description="Segments between stations (0 = automatic, square-ish cells)")
    symmetric: BoolProperty(name="Mirror section", default=True, update=_rebuild_cb,
                            description="X-mirror exact sections: vertex 0 and N/2 on the centreline, no twist or sideways offset, roll-free loops")
    cap_start: EnumProperty(name="Start", items=CAPS, default='DOME', update=_rebuild_cb, description="Cap at the spine start (t = 0)")
    cap_end: EnumProperty(name="End", items=CAPS, default='DOME', update=_rebuild_cb, description="Cap at the spine end (t = 1)")
    support: BoolProperty(name="Support loops", default=True, update=_rebuild_cb, description="Extra loop next to each capped end so Subdivision keeps the end shape")
    stations: CollectionProperty(type=LR_Station)
    wheels: BoolProperty(name="Wheels", default=True, update=_rebuild_cb,
                         description="Car rigs: tyres with rims / wheel discs at the four wheel-arch positions, as separate quad parts (children '<car>.wheel.*')")
    wheel_diameter: FloatProperty(name="Diameter", default=0.0, min=0.0, max=1.5, update=_rebuild_cb, unit='LENGTH',
                                  description="Tyre outer diameter (0 = the car preset's tyre, which also sizes the arches)")
    wheel_width: FloatProperty(name="Width", default=0.225, min=0.08, max=0.5, update=_rebuild_cb, unit='LENGTH', description="Tyre width")
    wheel_style: EnumProperty(name="Rim style", items=[('STRAIGHT', "Straight spokes", ""), ('TWISTED', "Twisted spokes", ""), ('SPLIT', "Split / mesh", ""),
                                                      ('DISC', "Solid disc", "")], default='STRAIGHT', update=_rebuild_cb, description="Rim / wheel-disc style")
    wheel_spokes: IntProperty(name="Spokes", default=5, min=3, max=12, update=_rebuild_cb, description="Spoke count (also the lug-nut count)")
    wheel_offset: FloatProperty(name="Offset", default=0.0, min=-0.1, max=0.1, update=_rebuild_cb, unit='LENGTH',
                                description="Move the wheels out (+) or in (-) from the track width, in metres per side")
    active_station: IntProperty(name="Active station", default=0, min=0, update=_station_active_cb,
                                description="Station shown highlighted (yellow) in the viewport overlay; Edit Mode selection of a station loop sets it")
    status: StringProperty(default='')
    message: StringProperty(default='')
    report: StringProperty(default='')


# --------------------------------------------------------------------------- vehicle package (hard points)
_pkg_busy = set()


def _package_cb(self, context):
    ob = self.id_data
    if not isinstance(ob, bpy.types.Object) or ob.name in _pkg_busy or not self.auto:
        return
    try:
        apply_package(ob)
    except Exception as e:
        ob.loftrig.status, ob.loftrig.message = 'RED', str(e)[:200]


def _pkg_props():
    from . import package as PK
    d = PK.DEFAULTS['SALOON']
    ann = {}
    for key, label, desc, lo, hi in PK.FIELDS:
        ann[key] = FloatProperty(name=label, description=desc, default=d[key], min=lo, max=hi, update=_package_cb)
    ann['doors'] = IntProperty(name="Doors", default=4, min=2, max=4, update=_package_cb, description="2 or 4 side doors")
    ann['shut_lines'] = BoolProperty(name="Shut lines", default=True, update=_package_cb, description="Groove the panel cut lines")
    ann['glass'] = EnumProperty(name="Glass", items=[('NONE', "Surface", ""), ('FLUSH', "Flush", ""), ('INSET', "Inset", "")], default='FLUSH', update=_package_cb)
    ann['lamps'] = BoolProperty(name="Lamp pockets", default=True, update=_package_cb, description="Recessed lamp pockets with a lens")
    ann['shut_gap_mm'] = FloatProperty(name="Shut gap (mm)", default=4.0, min=1.0, max=12.0, update=_package_cb,
                                       description="Panel and glass gap, lip to lip, with support loops on both sides")
    ann['face_style_front'] = EnumProperty(name="Face style front", items=[('AUTO', 'Auto (vehicle default)', ''), ('INSERTS', 'Inserts', 'Sockets in the body + separate grille / lamp parts'), ('CARVED', 'Carved', '0.9/0.10 carved face')], default='AUTO', update=_package_cb)
    ann['face_style_rear'] = EnumProperty(name="Face style rear", items=[('AUTO', 'Auto (vehicle default)', ''), ('INSERTS', 'Inserts', 'Sockets in the body + separate lamp parts'), ('CARVED', 'Carved', '0.9/0.10 carved face')], default='AUTO', update=_package_cb)
    ann['grille_shape'] = EnumProperty(name="Grille", items=[(k, k.replace('_', ' ').title(), "") for k in ('WIDE', 'TALL', 'SPLIT', 'NARROW_SLOT')],
                                       default='WIDE', update=_package_cb, description="Front mask grille graphic preset")
    ann['tail_full_width'] = BoolProperty(name="Full-width tail lamps", default=False, update=_package_cb)
    ann['colour'] = EnumProperty(name="Colours", items=[('PANEL', "Panels", ""), ('ZONE', "Zones", ""), ('FACE', "Front / rear face", "")], default='PANEL', update=_package_cb)
    ann['auto'] = BoolProperty(name="Live", default=True, description="Regenerate the body when a hard point changes")
    ann['preset'] = StringProperty(default='')
    return ann


LR_Package = type('LR_Package', (bpy.types.PropertyGroup,), {'__annotations__': _pkg_props()})


def package_of(ob):
    from . import package as PK
    pk = ob.loftrig_package
    return {k: getattr(pk, k) for k in PK.KEYS}


def fill_package(ob, preset, pkg=None):
    from . import package as PK
    _pkg_busy.add(ob.name)
    try:
        d = PK.merged(preset, pkg)
        pk = ob.loftrig_package
        for k in PK.KEYS:
            setattr(pk, k, d[k])
        pk.doors = PK.SHAPE[preset]['doors']
        pk.preset = preset
    finally:
        _pkg_busy.discard(ob.name)


def fill_stations(p, stations, generated=True):
    p.stations.clear()
    for k, s in enumerate(stations):
        it = p.stations.add()
        for key in ('t', 'sx', 'sy', 'twist', 'ox', 'oy', 'blend'):
            setattr(it, key, s.get(key, 0.0))
        sh = s.get('shape')
        it.shape = sh if isinstance(sh, str) else json.dumps(list(sh)) if isinstance(sh, (list, tuple)) else ''
        it.sid = s.get('sid', k + 1 if generated else -1)
    p.active_station = min(p.active_station, max(0, len(p.stations) - 1))


def set_spec(ob, spec, stations=None, spine=None):
    """Replace a rig's spec (stations and spine object too) and rebuild. The spec keeps the generated stations and spine;
    stations / spine are the edited ones to use on the rig (default: as generated)."""
    claim_spine(ob)
    p = ob.loftrig
    live = p.live
    p.live = False
    try:
        ob['loftrig_spec'] = json.dumps({k: v for k, v in spec.items() if k != '_inserts'}, default=str)
        fill_stations(p, stations or spec['stations'])
        if p.spine and p.spine.type == 'CURVE':
            sp = p.spine.data.splines[0] if len(p.spine.data.splines) else None
            pts = spine or spec['spine']
            if sp is None or len(sp.points) != len(pts):
                p.spine.data.splines.clear()
                sp = p.spine.data.splines.new('POLY')
                sp.points.add(len(pts) - 1)
            inv = spine_matrix(ob, p.spine).inverted()
            for pt, co in zip(sp.points, pts):
                pt.co = (*(inv @ Vector(co)), 1.0)
    finally:
        p.live = live
    _last_fp.pop(ob.name, None)
    rebuild(ob)


def apply_package(ob, keep_edits=True):
    """Regenerate a car from its hard points. keep_edits: carry station and spine edits onto the new shape (0.18)."""
    claim_spine(ob)
    old = json.loads(ob.get('loftrig_spec', '{}'))
    pk = ob.loftrig_package
    preset = pk.preset or old.get('preset', 'SALOON')
    spec = TP.car(preset, package=package_of(ob), doors=2 if pk.doors < 3 else 4, arches=bool(old.get('arches', True)), character=old.get('character_mode', 'CREASE'),
                  shut_lines=pk.shut_lines, glass=None if pk.glass == 'NONE' else pk.glass, lamps=pk.lamps, shut_gap=pk.shut_gap_mm / 1000.0,
                  face_style=(pk.face_style_front, pk.face_style_rear))
    spec['face_params'] = dict(grille_shape=pk.grille_shape, tail_full_width=pk.tail_full_width)
    spec['colour_by'] = pk.colour
    stations = spine = None
    p = ob.loftrig
    if keep_edits and old.get('stations') and old.get('preset', preset) == preset:
        cur = [dict(t=s.t, sx=s.sx, sy=s.sy, twist=s.twist, ox=s.ox, oy=s.oy, blend=s.blend, shape=s.shape or None, sid=s.sid) for s in p.stations]
        stations = ED.merge_stations(cur, old['stations'], spec['stations'])
        if p.spine and old.get('spine'):
            spine = ED.merge_spine(spine_points(ob), old['spine'], spec['spine'])
    set_spec(ob, spec, stations, spine)
    return spec


class NotRig(ValueError):
    pass


def spec_of(ob):
    if ob is None:
        raise NotRig("Nothing is active - select a Loftrig rig")
    spec = json.loads(ob.get('loftrig_spec', '{}'))
    p = ob.loftrig
    if spec.get('kind') == 'REVOLVE':
        if ob.get('loftrig_revolve_props'):               # 0.18: Points and Segments work on nacelles too
            spec.update(points=p.points, segments=max(8, p.segments))
        return spec
    if not p.is_rig or (not spec.get('spine') and not p.spine):
        if ob.get('loftrig_recipe'):
            raise NotRig(f"'{ob.name}' is a joined body, not a rig. Use 'Edit Source Rigs' to edit its rigs, then 'Rejoin'")
        raise NotRig(f"'{ob.name}' has no Loftrig rig data (spine and stations). Select a rig, or add one from Add Template")
    spec.update(points=p.points, segments=p.segments, symmetric=p.symmetric, cap_start=p.cap_start, cap_end=p.cap_end,
                support=p.support)
    if len(p.stations) >= 2:
        spec['stations'] = [dict(idx=k_, t=s.t, sx=s.sx, sy=s.sy, twist=s.twist, ox=s.ox, oy=s.oy, blend=s.blend, **({'shape': json.loads(s.shape)} if s.shape else {})) for k_, s in enumerate(p.stations)]
    if p.spine:
        spec['spine'] = [tuple(v) for v in spine_points(ob)]
    for key, src in (('profile_a', p.profile_a), ('profile_b', p.profile_b)):
        if src:
            pts2, closed = profile_from_object(src)
            spec['closed'] = closed if key == 'profile_a' else spec.get('closed', True)
            if closed:
                pts2 = PR.normalise_size(PR.resample_closed(pts2, 256, spec['symmetric']))[0]
            spec[key] = pts2
    return spec


def build_from_spec(spec):
    if spec.get('kind') == 'REVOLVE':
        bm, _ = LF.revolve(spec['meridian'], spec['segments'], spec['axis'], spec['origin'], spec['points'])
        return bm
    bm, grid, ts = LF.build_bmesh(LF.Loft(spec))
    surf = JN.surface_cache(bm, grid) if spec.get('arches') else None
    for a in spec.get('arches', []):
        JN.wheel_arch(bm, grid, a['centre'], a['r'], depth=a.get('depth', 0.22), flare=a.get('flare', 0.025), surface=surf,
                          corner=a.get('corner'), r1_corner=a.get('r1_corner'), reach=a.get('reach', 0.0))
    if spec.get('template') == 'CAR' and spec.get('angle_relax', True):
        spec['_relaxed'] = QC.angle_relax(bm, pin_z=(spec.get('belt_snap') or {}).get('z'))          # 0.9: arch corners and section sliver cells back inside 10-170 deg
    if spec.get('template') == 'CAR' and spec.get('zones', True):
        from . import zones as ZN
        ZN.apply_zones(bm, spec, grid, ts)
        if spec.get('panels') and spec.get('package'):
            from . import panels as PN
            PN.apply_panels(bm, spec, grid, ts)
            if spec.get('smooth_shut', spec.get('preset') == 'SUV'):     # 0.12: tailgate cut line smoothed across the rows
                spec['_shut_smooth'] = PN.smooth_cut_line(bm, 'bootlid')
            if spec.get('face_cuts', True):
                from . import faces as FZ
                spec['_face_cuts'] = FZ.cut_face_areas(bm, spec)
            if spec.get('shut_lines') or spec.get('glass_depth'):
                if spec.get('shut_mode', 'GAP') == 'VGROOVE' and spec.get('shut_lines'):
                    PN.shut_lines(bm, spec.get('shut_depth', 0.006))
                else:
                    spec['_shut_info'] = PN.real_shut_lines(bm, gap=spec.get('shut_gap', 0.004), depth=spec.get('shut_depth', 0.002),
                                                            support=spec.get('shut_support', 0.004), glass=True,
                                                            glass_depth=spec.get('glass_depth', 0.0), closures=bool(spec.get('shut_lines')),
                                                            skip_lamps=any(o.get('op') == 'LAMP' for o in spec.get('zone_ops', [])) or 'INSERTS' in (spec.get('face_style') or {}).values(),
                                                            lamp_edges=spec.get('character_mode') != 'SUPPORT')
                if spec.get('angle_relax', True):           # 0.10: shut-line T-junctions can leave ~180 deg corners: relax those few verts
                    _keep = [v.co.copy() for v in bm.verts]; _x0 = QC.self_intersections(bm)
                    spec['_relaxed_shut'] = QC.angle_relax(bm, iters=6, min_edge=0.006, pin_z=(spec.get('belt_snap') or {}).get('z'))
                    if QC.self_intersections(bm) > _x0:     # never trade an angle for a crossing: undo the pass
                        for v, c in zip(bm.verts, _keep):
                            v.co = c
                        bm.normal_update(); spec['_relaxed_shut'] = 'undone: would self-intersect'
        ZN.apply_ops(bm, spec.get('zone_ops', []))
        if spec.get('face_zones', True) and spec.get('car'):
            from . import faces as FZ
            spec['_face_info'] = FZ.apply_face_zones(bm, spec, keep_cut=True)
            fs_ = spec.get('face_style') or {}
            ends_ = {e for e, k in ((-1, 'front'), (1, 'rear')) if fs_.get(k) == 'INSERTS'}
            if ends_:                                   # 0.11: sockets in the body + separate insert parts
                from . import inserts as INS
                spec['_inserts'], spec['_insert_info'] = INS.build(bm, spec, ends_)
    return bm


def _sync_inserts(ob, parts):
    """0.11: insert parts as child objects named '<body>.insert.<part>'; stale ones removed, existing ones updated in place."""
    have = {}
    for ch in list(ob.children):
        key = ch.get('loftrig_insert')
        if not key and '.insert.' in ch.name:
            key = True
        if key is True or (key is not None and not isinstance(key, str)):                # before 0.18: the part is in the name
            key = _base_name(ch.name.split('.insert.')[-1])
        if not key:
            continue
        if key in parts and key not in have:
            have[key] = ch
        else:
            KP.remove_object(ch)
    for key, pbm in sorted(parts.items()):
        o = have.get(key)
        if o is None:
            nm = f'{ob.name}.insert.{key}'
            o = bpy.data.objects.new(nm, bpy.data.meshes.new(nm))
            (ob.users_collection[0] if ob.users_collection else bpy.context.scene.collection).objects.link(o)
            o.parent = ob
            md = o.modifiers.new('Subdivision', 'SUBSURF'); md.levels = md.render_levels = 2
        o['loftrig_insert'] = key
        KP.write_mesh(o, pbm, smooth=True)
        pbm.free()


def _base_name(n):
    """A name without Blender's '.001' copy suffix."""
    return n[:-4] if len(n) > 4 and n[-4] == '.' and n[-3:].isdigit() else n


def wheel_params(ob, spec):
    p = ob.loftrig
    P = spec.get('car') or {}
    pos, r = TP.car_wheels(P)
    if p.wheel_diameter > 0:
        r = p.wheel_diameter / 2
    return pos, dict(tyre_r=r, tyre_w=p.wheel_width, style=p.wheel_style, spokes=p.wheel_spokes, lugs=p.wheel_spokes)


def sync_wheels(ob, spec):
    """0.16: car wheels as child objects '<car>.wheel.<FR|FL|RR|RL>.<part>' at the arch centres (left side mirrored)."""
    from . import wheels as WH
    want = spec.get('template') == 'CAR' and ob.loftrig.wheels and spec.get('car')
    old = {}
    for ch in list(ob.children):
        key = ch.get('loftrig_wheel_key') or (_base_name(ch.name.split('.wheel.')[-1]) if '.wheel.' in ch.name else None)
        if not key:
            continue
        if want and key not in old:
            old[key] = ch
        else:
            KP.remove_object(ch)
    if not want:
        ob['loftrig_wheels_fp'] = ''
        return 0
    pos, prm = wheel_params(ob, spec)
    fp = json.dumps([pos, prm, ob.loftrig.wheel_offset], default=str)
    if ob.get('loftrig_wheels_fp') == fp and old:
        return len(old)
    parts, p_ = WH.build_parts(**prm)
    col = ob.users_collection[0] if ob.users_collection else bpy.context.scene.collection
    done = set()
    for k, (x, y, z) in enumerate(pos):
        tag = "FR FL RR RL".split()[k]
        sx = 1.0 if x >= 0 else -1.0
        for nm, pbm in parts.items():
            key = f'{tag}.{nm}'
            o = old.get(key)
            if o is None:
                me = bpy.data.meshes.new(f'{ob.name}.wheel.{key}')
                o = bpy.data.objects.new(me.name, me)
                col.objects.link(o)
                o.parent = ob
                md = o.modifiers.new('Subdivision', 'SUBSURF'); md.levels = 1; md.render_levels = 2
            KP.write_mesh(o, pbm, smooth=True)
            o.location = (x + sx * ob.loftrig.wheel_offset, y, z)
            o.rotation_euler = (0, 0, math.pi if x < 0 else 0.0)
            o['loftrig_wheel_part'], o['loftrig_wheel_key'] = nm, key
            done.add(key)
    for key, ch in old.items():
        if key not in done:
            KP.remove_object(ch)
    for pbm in parts.values():
        pbm.free()
    ob['loftrig_wheels_fp'] = fp
    return len(done)


class LR_OT_car_wheels(bpy.types.Operator):
    bl_idname = 'object.loftrig_car_wheels'
    bl_label = "Update Car Wheels"
    bl_description = "Rebuild the car rig's wheels (tyre, rim / disc, spokes, hub, nuts) at the four arch positions from the Wheels settings"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        ob = context.active_object
        spec = spec_of(ob)
        if spec.get('template') != 'CAR':
            self.report({'ERROR'}, "Select a Loftrig car rig (Add Template > Car)"); return {'CANCELLED'}
        ob['loftrig_wheels_fp'] = ''
        n = sync_wheels(ob, spec)
        self.report({'INFO'}, f"{n} wheel parts")
        return {'FINISHED'}


def shares_spine(ob):
    """True for a duplicated rig that still uses the original's spine. A spine picked on purpose is left alone: a copy carries
    the original's 'loftrig_uid', another rig does not."""
    sp = ob.loftrig.spine
    par = sp.parent if sp else None
    return bool(par and par != ob and par.loftrig.is_rig and par.loftrig.spine == sp and par.get('loftrig_uid') == ob.get('loftrig_uid'))


def claim_spine(ob):
    """0.18: give a duplicated rig its own spine (and its own mesh, for a linked duplicate)."""
    if not ob.loftrig.is_rig or not shares_spine(ob):
        return False
    p, src = ob.loftrig, ob.loftrig.spine
    new = src.copy()
    if src.data:
        new.data = src.data.copy()
    new.name = ob.name + '_spine'
    for c in ob.users_collection or [bpy.context.scene.collection]:
        c.objects.link(new)
    new.parent = ob
    new.matrix_parent_inverse = src.matrix_parent_inverse.copy()
    ob['loftrig_uid'] = _uid()
    if ob.data.users > 1:
        ob.data = ob.data.copy()
    live = p.live
    p.live = False
    p.spine = new
    p.live = live
    _last_fp.pop(ob.name, None)
    return True


def _uid():
    import uuid
    return uuid.uuid4().hex


def rebuild(ob):
    if ob.name in _busy:
        return
    claim_spine(ob)
    _busy.add(ob.name)
    try:
        try:
            _last_fp[ob.name] = _fingerprint(ob)
        except Exception:
            pass
        spx = spec_of(ob)
        bm = build_from_spec(spx)
        _sync_inserts(ob, spx.get('_inserts') or {})
        try:
            sync_wheels(ob, spx)
        except Exception as e:                       # wheels never block the body rebuild
            ob['loftrig_wheels_error'] = str(e)[:200]
        sp_ = json.loads(ob.get('loftrig_spec', '{}'))
        swapped = False
        if sp_.get('colour_by') == 'FACE' and bm.faces.layers.int.get('lr_face') is not None:
            from . import faces as FZ
            swapped = FZ.ensure_materials(ob)
            fl = bm.faces.layers.int.get('lr_face')
            for f in bm.faces:
                f.material_index = f[fl]
        elif sp_.get('colour_by') == 'PANEL' and bm.faces.layers.int.get('lr_panel') is not None:
            from . import panels as PN
            swapped = PN.ensure_materials(ob)
            pl = bm.faces.layers.int.get('lr_panel')
            for f in bm.faces:
                f.material_index = f[pl]
        elif bm.faces.layers.int.get('lr_zone') is not None:
            from . import zones as ZN
            swapped = ZN.ensure_materials(ob)
        KP.write_mesh(ob, bm, reset_index=swapped)
        st = QC.mesh_stats(bm, closed=not bool(bm and any(e.is_boundary for e in bm.edges)))
        lv, items = QC.grade(st, closed=st['boundary_edges'] == 0)
        ob.loftrig.status, ob.loftrig.message = lv, ' | '.join(i[1] for i in items)[:400]
        bm.free()
    finally:
        _busy.discard(ob.name)


def make_rig(context, name, spec, spine_obj=True):
    me = bpy.data.meshes.new(name)
    ob = bpy.data.objects.new(name, me)
    context.collection.objects.link(ob)
    ob['loftrig_spec'] = json.dumps({k: v for k, v in spec.items() if k != '_inserts'}, default=str)
    p = ob.loftrig
    p.live = False
    p.is_rig = True
    ob['loftrig_uid'] = _uid()
    if spec.get('kind') == 'REVOLVE':
        p.points, p.segments = spec['points'], spec['segments']
        ob['loftrig_revolve_props'] = True
    else:
        p.points, p.symmetric = spec['points'], spec.get('symmetric', False)
        p.segments = spec['segments'] if isinstance(spec['segments'], int) else 0
        p.cap_start, p.cap_end, p.support = spec['cap_start'], spec['cap_end'], spec.get('support', True)
        fill_stations(p, spec['stations'])
        if spine_obj:
            cu = bpy.data.curves.new(name + "_spine", 'CURVE')
            cu.dimensions = '3D'
            sp = cu.splines.new('POLY')
            sp.points.add(len(spec['spine']) - 1)
            for pt, co in zip(sp.points, spec['spine']):
                pt.co = (co[0], co[1], co[2], 1.0)
            so = bpy.data.objects.new(name + "_spine", cu)
            context.collection.objects.link(so)
            so.parent = ob
            p.spine = so
    p.live = True
    rebuild(ob)
    for o in context.selected_objects:
        o.select_set(False)
    ob.select_set(True)
    context.view_layer.objects.active = ob
    return ob


# --------------------------------------------------------------------------- operators
def make_submarine(context, stern='CROSS', pumpjet=True, length=20.0, diameter=2.0):
    """0.16: submarine = hull rig + sail + stern-plane rigs joined quad-clean (editable: Edit Source Rigs / Rejoin),
    plus sail planes and a pump-jet shroud as separate quad parts."""
    sub = TP.submarine(length, diameter, stern, pumpjet)
    hull = make_rig(context, "Sub_Hull", sub['hull'])
    rigs = [(make_rig(context, "Sub_Sail", sub['sail']), False)]
    for nm, spc, mir in sub['parts']:
        rigs.append((make_rig(context, "Sub_" + nm, spc), mir))
    rc = dict(op='PART', host=hull.name, parts=[dict(name=o.name, mirror=m) for o, m in rigs], mirror=True, fillet=0.12, band=3,
              margin=1, auto_fix=True, hooks=[], pylons=[])
    bm, info = run_recipe(rc)
    res = write_result(context, rc, bm, info, name="Submarine")
    extra = [make_rig(context, "Sub_SailPlanes", dict(sub['sail_planes'], template='PLANE'))]
    if sub.get('shroud'):
        extra.append(make_rig(context, "Sub_PumpJet", sub['shroud']))
    for o in extra:
        o['loftrig_part_of'] = res.name
    for o in context.selected_objects:
        o.select_set(False)
    res.select_set(True)
    context.view_layer.objects.active = res
    res['loftrig_sub'] = json.dumps(dict(stern=stern, pumpjet=pumpjet, extras=[o.name for o in extra]))
    return res


class LR_OT_add_template(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_template'
    bl_label = "Add Form Template"
    bl_description = "One-click starting form; every station stays editable"
    bl_options = {'REGISTER', 'UNDO'}
    template: EnumProperty(name="Template", items=[('FUSELAGE', "Fuselage / hull", ""), ('WING', "Wing / fin", ""),
                                                   ('NACELLE', "Nacelle / engine", ""), ('DUCT', "Duct / pipe", ""),
                                                   ('CAR', "Car body (saloon)", ""), ('CAR_SALOON', "Car - saloon (three-box)", ""),
                                                   ('CAR_SPORTS', "Car - sports (fastback)", ""), ('CAR_SUV', "Car - SUV", ""),
                                                   ('TYRE', "Tyre (closed spine)", ""), ('SUBMARINE', "Submarine (nuclear)", "")])
    stern: EnumProperty(name="Stern planes", items=[('CROSS', "Cruciform (+)", "Upper and lower rudder and a horizontal pair"),
                                                    ('X', "X-stern", "Two mirrored pairs at +-40 deg")], default='CROSS',
                        description="Submarine stern control surfaces")
    pumpjet: BoolProperty(name="Pump-jet shroud", default=True, description="Submarine: ducted propulsor shroud around the tail cone")
    arches: BoolProperty(name="Wheel arches", default=True,
                         description="Cut wheel-arch openings with a flared lip and return flange (check the grade afterwards)")
    length: FloatProperty(name="Length / span", default=10.0, min=0.1)
    width: FloatProperty(name="Width / root chord", default=1.6, min=0.01)
    height: FloatProperty(name="Height", default=1.8, min=0.01)
    sweep: FloatProperty(name="Sweep", default=25.0, min=-60, max=60)
    taper: FloatProperty(name="Taper", default=0.4, min=0.05, max=2.0)
    dihedral: FloatProperty(name="Dihedral", default=5.0, min=-30, max=30)
    twist: FloatProperty(name="Washout", default=-3.0, min=-20, max=20)
    points: IntProperty(name="Points", default=32, min=8, max=128)

    def execute(self, context):
        t = self.template
        if t == 'SUBMARINE':
            ob = make_submarine(context, self.stern, self.pumpjet)
            return {'FINISHED'}
        if t == 'FUSELAGE':
            spec = TP.fuselage(self.length, self.width, self.height, points=self.points)
        elif t == 'WING':
            spec = TP.wing(self.length, self.width, self.taper, self.sweep, self.dihedral, self.twist, points=self.points)
        elif t == 'NACELLE':
            spec = TP.nacelle(self.length, self.width)
        elif t.startswith('CAR'):
            spec = TP.car(t[4:] or 'SALOON', arches=self.arches)
            spec['colour_by'] = 'PANEL'                   # as the Package panel shows it, so material slots stay the same later
        elif t == 'TYRE':
            spec = TP.tyre()
        else:
            spec = TP.duct(self.length, self.width, self.height, points=self.points)
        ob = make_rig(context, t.title(), spec)
        ob.location = context.scene.cursor.location
        if t.startswith('CAR'):
            fill_package(ob, t[4:] or 'SALOON')
        return {'FINISHED'}


class LR_OT_zone_op(bpy.types.Operator):
    bl_idname = 'object.loftrig_zone_op'
    bl_label = "Zone Operation (experimental)"
    bl_description = "Inset / recess, split bumper or shut line on a car zone (applied to the current mesh; a rebuild resets it)"
    bl_options = {'REGISTER', 'UNDO'}
    op: EnumProperty(name="Operation", items=[('INSET', "Inset / recess", ""), ('SPLIT_BUMPER', "Split bumper", ""), ('SHUT_LINE', "Shut line", "")])
    zone: EnumProperty(name="Zone", items=[(n, n.replace('_', ' ').title(), "") for n in
                                           ('windshield', 'side_glass', 'rear_window', 'headlights', 'taillights', 'front_bumper',
                                            'rear_bumper', 'front_fender', 'rear_fender')])

    def execute(self, context):
        import bmesh as _bm
        from . import zones as ZN
        ob = context.active_object
        if ob is None or ob.type != 'MESH' or 'lr_zone' not in ob.data.attributes:
            self.report({'ERROR'}, "Select a Loftrig car body")
            return {'CANCELLED'}
        bm = _bm.new()
        bm.from_mesh(ob.data)
        res = ZN.OPS[self.op](bm, self.zone)
        bm.to_mesh(ob.data)
        ob.data.update()
        bm.free()
        self.report({'INFO'}, str(res))
        return {'FINISHED'}


class LR_OT_add_wheel(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_wheel'
    bl_label = "Add Wheel"
    bl_description = "Tyre, rim, spokes, hub, lug nuts and optional hubcap as separate all-quad parts under one empty"
    bl_options = {'REGISTER', 'UNDO'}
    tyre_r: FloatProperty(name="Tyre radius", default=0.33, min=0.1, max=1.0)
    tyre_w: FloatProperty(name="Tyre width", default=0.225, min=0.08, max=0.5)
    aspect: FloatProperty(name="Aspect (sidewall)", default=0.45, min=0.2, max=0.9)
    rim_w: FloatProperty(name="Rim width", default=0.20, min=0.08, max=0.45)
    dish: FloatProperty(name="Dish depth", default=0.025, min=0.0, max=0.08)
    style: EnumProperty(name="Spokes", items=[('STRAIGHT', "Straight", ""), ('TWISTED', "Twisted", ""), ('SPLIT', "Split / mesh", ""), ('DISC', "Solid disc", "")])
    spokes: IntProperty(name="Spoke count", default=5, min=3, max=12)
    spoke_w: FloatProperty(name="Spoke width", default=0.035, min=0.01, max=0.08)
    twist: FloatProperty(name="Twist", default=25.0, min=-90, max=90)
    lugs: IntProperty(name="Lug nuts", default=5, min=4, max=6)
    hubcap: EnumProperty(name="Hubcap", items=[('NONE', "None", ""), ('FLAT', "Flat", ""), ('DOME', "Domed", "")])
    tread: BoolProperty(name="Tread band", default=True)

    def execute(self, context):
        from . import wheels as WH
        kw = {k: getattr(self, k) for k in ('tyre_r', 'tyre_w', 'aspect', 'rim_w', 'dish', 'style', 'spokes', 'spoke_w', 'twist', 'lugs', 'hubcap', 'tread')}
        kw['tyre_w'] = min(kw['tyre_w'], kw['rim_w'] + 0.06)
        WH.make_wheel(context, 'Wheel', tuple(context.scene.cursor.location), **kw)
        return {'FINISHED'}


class LR_OT_fit_wheels(bpy.types.Operator):
    bl_idname = 'object.loftrig_fit_wheels'
    bl_label = "Fit Wheels to Car"
    bl_description = "Four detailed wheels with optional hubcaps at the arch positions, in place of the rig's own wheels"
    bl_options = {'REGISTER', 'UNDO'}
    style: EnumProperty(name="Spokes", items=[('STRAIGHT', "Straight", ""), ('TWISTED', "Twisted", ""), ('SPLIT', "Split / mesh", ""), ('DISC', "Solid disc", "")])
    spokes: IntProperty(name="Spoke count", default=5, min=3, max=12)
    hubcap: EnumProperty(name="Hubcap", items=[('NONE', "None", ""), ('FLAT', "Flat", ""), ('DOME', "Domed", "")])

    def execute(self, context):
        from . import wheels as WH
        ob = context.active_object
        try:
            spec = spec_of(ob)
            P = spec['car']
        except Exception:
            self.report({'ERROR'}, "Select a Loftrig car body")
            return {'CANCELLED'}
        pos, r = TP.car_wheels(P)
        if ob.loftrig.wheels:                             # these replace the rig's own wheels
            ob.loftrig.wheels = False
        for e in KP.parts_of(ob, 'WHEELS'):
            for ch in list(e.children):
                KP.remove_object(ch)
            KP.remove_object(e)
        for k, (x, y, z) in enumerate(pos):
            e, _ = WH.make_wheel(context, f'Wheel_{"FR FL RR RL".split()[k]}', (x, y, z), mirror=x < 0,
                                 tyre_r=r, tyre_w=0.225, style=self.style, spokes=self.spokes, hubcap=self.hubcap)
            e.parent = ob
            e['loftrig_owner'], e['loftrig_kind'], e['loftrig_key'] = ob, 'WHEELS', str(k)
        return {'FINISHED'}


def rebuild_any_mode(ob):
    """0.15: rebuild from Edit Mode too: leave Edit Mode, rebuild, come back. Mesh edits are replaced by the rig's
    result (use Sync Stations from Mesh first to keep station-loop edits). Returns the mode it ran from."""
    mode = ob.mode
    if mode == 'EDIT':
        bpy.ops.object.mode_set(mode='OBJECT')
    try:
        rebuild(ob)
    finally:
        if mode == 'EDIT':
            bpy.ops.object.mode_set(mode='EDIT')
    return mode


class LR_OT_rebuild(bpy.types.Operator):
    bl_idname = 'object.loftrig_rebuild'
    bl_label = "Rebuild Rig"
    bl_description = ("Regenerate the mesh from spine, profiles and stations. Works in Edit Mode too (leaves it, rebuilds, "
                      "returns); mesh edits are replaced - run Sync Stations from Mesh first to keep station-loop edits")
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        ob = context.active_object
        if not ob or not ob.loftrig.is_rig:
            self.report({'WARNING'}, "Select a Loftrig object")
            return {'CANCELLED'}
        if context.view_layer.objects.active is not ob:
            context.view_layer.objects.active = ob
        rebuild_any_mode(ob)
        return {'FINISHED'}


def _station_rings(ob, me=None):
    """{station index: [vertex indices ordered by ring index]} from the 'lr_station' / 'lr_ring' mesh attributes."""
    me = me or ob.data
    a, r = me.attributes.get('lr_station'), me.attributes.get('lr_ring')
    if a is None or r is None:
        return {}
    out = {}
    for i, (sv, rv) in enumerate(zip(a.data, r.data)):
        if sv.value > 0:                       # stored 1-based (0 = not on a station loop)
            out.setdefault(sv.value - 1, []).append((rv.value, i))
    return {k: [i for _, i in sorted(v)] for k, v in out.items()}


def _ring_points(triples):
    """{station: {ring index: position}} from (station, ring, position) triples; the first vertex of a ring index wins."""
    out = {}
    for sv, rv, co in triples:
        if sv > 0:
            out.setdefault(sv - 1, {}).setdefault(rv, co)
    return out


def _mesh_rings(me):
    a, r = me.attributes.get('lr_station'), me.attributes.get('lr_ring')
    if a is None or r is None or a.domain != 'POINT':
        return {}
    return _ring_points(((sv.value, rv.value, v.co.copy()) for sv, rv, v in zip(a.data, r.data, me.vertices)))


def sync_stations_from_mesh(ob, shape=False, eps=2e-5):
    """0.15: read edited station loops back into the station data. 0.18: each loop is compared with the loop the rig generates
    now, and only loops that moved are synced (on cars, arches and quad repair also move loops: that is not an edit).
    Width / height scale by the loop's extent against the generated one; offsets follow its centre. Returns a report."""
    rings = _mesh_rings(ob.data)
    spec = spec_of(ob)
    if spec.get('kind') == 'REVOLVE':
        raise NotRig(f"'{ob.name}' is a revolved body: it has no stations")
    ref_bm = build_from_spec(spec_of(ob))
    sl, rl = ref_bm.verts.layers.int['lr_station'], ref_bm.verts.layers.int['lr_ring']
    ref = _ring_points(((v[sl], v[rl], v.co.copy()) for v in ref_bm.verts))
    ref_bm.free()
    for part in (spec.get('_inserts') or {}).values():
        part.free()
    lo = LF.Loft(spec)
    lo0 = LF.Loft(dict(spec, stations=[dict(d, shape=None) for d in spec['stations']])) if shape else None
    p = ob.loftrig
    rep = []
    live = p.live
    p.live = False
    try:
        for k, s in enumerate(p.stations):
            new, old = rings.get(k, {}), ref.get(k, {})
            ids = sorted(set(new) & set(old))
            if len(ids) < 3:
                rep.append(f"#{k}: no loop"); continue
            if max((new[i] - old[i]).length for i in ids) < eps:
                continue
            t = s.t
            P, T, N, S = lo.frame(t)
            X = lambda d: [(d[i] - P).dot(S) for i in ids]
            Y = lambda d: [(d[i] - P).dot(N) for i in ids]
            x1, y1, x0, y0 = X(new), Y(new), X(old), Y(old)
            was = (s.sx, s.sy, s.ox, s.oy)
            if shape:
                base = lo0.section2d(t)[0]
                if max(ids) >= len(base) or len(ids) != len(base):
                    rep.append(f"#{k}: shape skipped ({len(ids)} loop verts, profile has {len(base)})")
                else:
                    # the loop edit goes into one radial factor per ring vertex; width, height and offsets stay
                    n_ = len(base)
                    d = list(lo.shape_at(t)) if lo.shapes else [0.0] * n_
                    for q in range(n_):
                        ax, ay = base[q]
                        L2 = ax * ax + ay * ay
                        if L2 > 1e-12:
                            d[q] += ((x1[q] - x0[q]) * ax + (y1[q] - y0[q]) * ay) / L2
                    if p.symmetric:
                        d = [0.5 * (d[q] + d[(n_ - q) % n_]) for q in range(n_)]
                    s.shape = json.dumps([round(v, 6) for v in d]) if max(abs(v) for v in d) > 1e-5 else ''
                    rep.append(f"#{k}: shape")
                    continue
            unit, vv, _ = lo.section2d(t)
            mid = lambda v: 0.5 * (max(v) + min(v))
            ext = lambda v: max(v) - min(v)
            fx, fy = ext(x1) / max(ext(x0), 1e-9), ext(y1) / max(ext(y0), 1e-9)
            nx, ny = mid([unit[i][0] for i in ids if i < len(unit)]), mid([unit[i][1] for i in ids if i < len(unit)])
            s.sx, s.sy = was[0] * fx, was[1] * fy
            s.oy = was[3] + mid(y1) - mid(y0) - ny * (fy - 1.0)
            if not p.symmetric:
                s.ox = was[2] + mid(x1) - mid(x0) - nx * (fx - 1.0)
            rep.append(f"#{k}: width {was[0]:.3f}->{s.sx:.3f}, height {was[1]:.3f}->{s.sy:.3f}, offset Y {was[3]:.3f}->{s.oy:.3f}")
    finally:
        p.live = live
    return rep


class LR_OT_sync_stations(bpy.types.Operator):
    bl_idname = 'object.loftrig_sync_stations'
    bl_label = "Sync Stations from Mesh"
    bl_description = ("Read edited station loops back into the stations: width, height and offsets are fitted to each "
                      "station's ring (found by the lr_station attribute), then the rig rebuilds. Scale / move whole loops; "
                      "turn on Fit loop shape to keep per-vertex edits")
    bl_options = {'REGISTER', 'UNDO'}

    shape: BoolProperty(name="Fit loop shape", default=False,
                        description="Also store each station's per-vertex loop shape (radial offsets per ring vertex, mirrored on symmetric rigs) so the rebuild keeps vertex edits, not only width / height / offset")

    def execute(self, context):
        ob = context.active_object
        if not ob or not ob.loftrig.is_rig:
            self.report({'WARNING'}, "Select a Loftrig rig"); return {'CANCELLED'}
        mode = ob.mode
        if mode == 'EDIT':
            bpy.ops.object.mode_set(mode='OBJECT')
        rep = sync_stations_from_mesh(ob, shape=self.shape)
        rebuild(ob)
        if mode == 'EDIT':
            bpy.ops.object.mode_set(mode='EDIT')
        ob.loftrig.report = ' | '.join(rep)[:1000]
        n = sum(1 for r in rep if 'no loop' not in r and 'skipped' not in r)
        self.report({'INFO'}, f"Synced {n} edited station loops from the mesh" if n else "No station loop was edited: nothing to sync")
        return {'FINISHED'}


class LR_OT_select_station(bpy.types.Operator):
    bl_idname = 'object.loftrig_select_station'
    bl_label = "Select Station Loop"
    bl_description = "Enter Edit Mode and select the active station's edge loop (by the lr_station attribute)"
    bl_options = {'REGISTER', 'UNDO'}
    index: IntProperty(name="Station", default=-1, description="Station index (-1 = the active station)")

    def execute(self, context):
        ob = context.active_object
        if not ob or not ob.loftrig.is_rig:
            self.report({'WARNING'}, "Select a Loftrig rig"); return {'CANCELLED'}
        k = ob.loftrig.active_station if self.index < 0 else self.index
        ob.loftrig.active_station = k
        if ob.mode == 'EDIT':
            bpy.ops.object.mode_set(mode='OBJECT')
        idx = set(_station_rings(ob).get(k, []))
        me = ob.data
        for v in me.vertices: v.select = v.index in idx
        for e in me.edges: e.select = all(i in idx for i in e.vertices)
        for f in me.polygons: f.select = False
        bpy.ops.object.mode_set(mode='EDIT')
        self.report({'INFO'}, f"Station #{k}: {len(idx)} vertices")
        return {'FINISHED'}


class LR_OT_select_spine(bpy.types.Operator):
    bl_idname = 'object.loftrig_select_spine'
    bl_label = "Edit Spine"
    bl_description = "Make the rig's spine curve active and enter its Edit Mode (the rig rebuilds live as you move points). Back to Rig returns"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        ob = context.active_object
        if ob and not ob.loftrig.is_rig and ob.parent and ob.parent.loftrig.is_rig:
            ob = ob.parent
        if not ob or not ob.loftrig.is_rig or not ob.loftrig.spine:
            self.report({'WARNING'}, "Select a Loftrig rig that has a spine object"); return {'CANCELLED'}
        sp = ob.loftrig.spine
        if context.object and context.object.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        sp.hide_set(False); sp.hide_viewport = False
        for o in context.selected_objects: o.select_set(False)
        sp.select_set(True)
        context.view_layer.objects.active = sp
        bpy.ops.object.mode_set(mode='EDIT')
        return {'FINISHED'}


class LR_OT_back_to_rig(bpy.types.Operator):
    bl_idname = 'object.loftrig_back_to_rig'
    bl_label = "Back to Rig"
    bl_description = "Leave the spine's Edit Mode and make its rig active again"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        sp = context.active_object
        rig = sp.parent if sp and sp.parent and sp.parent.loftrig.is_rig else None
        if rig is None and sp:
            rig = next((o for o in context.scene.objects if o.loftrig.is_rig and o.loftrig.spine == sp), None)
        if rig is None:
            self.report({'WARNING'}, "The active object is not a Loftrig spine"); return {'CANCELLED'}
        if sp.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        for o in context.selected_objects: o.select_set(False)
        rig.select_set(True)
        context.view_layer.objects.active = rig
        rebuild(rig)
        return {'FINISHED'}


class LR_UL_stations(bpy.types.UIList):
    bl_idname = 'LR_UL_stations'

    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        r = layout.row(align=True)
        r.label(text=f"#{index}", icon='RADIOBUT_ON' if index == data.active_station else 'RADIOBUT_OFF')
        r.prop(item, 't', text="t", emboss=False)
        r.label(text=f"{item.sx:.2f} x {item.sy:.2f}")

    def filter_items(self, context, data, propname):
        """0.18: listed from start to end of the spine, also after a station was moved past another."""
        st = getattr(data, propname)
        order = sorted(range(len(st)), key=lambda k: st[k].t)
        new = [0] * len(st)
        for place, k in enumerate(order):
            new[k] = place
        return [], new


def _station_rig(ob):
    if ob is None or not ob.loftrig.is_rig:
        raise NotRig("Select a Loftrig rig")
    if json.loads(ob.get('loftrig_spec', '{}')).get('kind') == 'REVOLVE':
        raise NotRig(f"'{ob.name}' is a revolved body: it has no stations. Use Points and Segments")
    return ob


class LR_OT_add_station(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_station'
    bl_label = "Add Station"
    bl_description = "Insert a station at a position along the spine, its values taken from the current shape there (the shape stays almost the same)"
    bl_options = {'REGISTER', 'UNDO'}
    t: FloatProperty(name="Position", default=0.5, min=0, max=1)

    def execute(self, context):
        ob = _station_rig(context.active_object)
        lo = LF.Loft(spec_of(ob))
        p = ob.loftrig
        if any(abs(s.t - self.t) < 1e-4 for s in p.stations):
            self.report({'WARNING'}, "There is already a station at this position"); return {'CANCELLED'}
        live = p.live
        p.live = False
        try:
            at = sum(1 for s in p.stations if s.t < self.t)
            it = p.stations.add()
            it.t, it.sid = self.t, -1
            for k in ('sx', 'sy', 'twist', 'ox', 'oy', 'blend'):
                setattr(it, k, lo.f[k](self.t))
            if lo.shapes:                                  # keep the custom loop shape between shaped stations
                it.shape = json.dumps([round(v, 6) for v in lo.shape_at(self.t)])
            p.stations.move(len(p.stations) - 1, at)       # 0.18: moves the whole entry, so shapes stay with their stations
            p.active_station = at
        finally:
            p.live = live
        rebuild_any_mode(ob)
        return {'FINISHED'}


class LR_OT_remove_station(bpy.types.Operator):
    bl_idname = 'object.loftrig_remove_station'
    bl_label = "Remove Station"
    bl_description = "Remove the active station; the shape runs smoothly between its neighbours (a rig needs at least two stations)"
    bl_options = {'REGISTER', 'UNDO'}
    index: IntProperty(name="Station", default=-1, min=-1, options={'SKIP_SAVE'}, description="Station index (-1 = the active station)")

    def execute(self, context):
        ob = _station_rig(context.active_object)
        p = ob.loftrig
        k = p.active_station if self.index < 0 else self.index
        if len(p.stations) <= 2:
            self.report({'WARNING'}, "A rig needs at least two stations"); return {'CANCELLED'}
        if not 0 <= k < len(p.stations):
            self.report({'WARNING'}, f"There is no station #{k}"); return {'CANCELLED'}
        p.stations.remove(k)
        p.active_station = max(0, min(k, len(p.stations) - 1))
        rebuild_any_mode(ob)
        return {'FINISHED'}


class LR_OT_three_view(bpy.types.Operator):
    bl_idname = 'object.loftrig_three_view'
    bl_label = "Form from Views"
    bl_description = "Build a rig from side (YZ), top (XY) and front-section (XZ) silhouettes: curves, meshes or Grease Pencil"
    bl_options = {'REGISTER', 'UNDO'}
    side: StringProperty(name="Side")
    top: StringProperty(name="Top")
    front: StringProperty(name="Front section")
    stations: IntProperty(name="Stations", default=12, min=3, max=64)
    points: IntProperty(name="Points", default=32, min=8, max=128)

    def execute(self, context):
        try:
            obs = [bpy.data.objects[n] for n in (self.side, self.top, self.front)]
        except KeyError:
            self.report({'ERROR'}, "Name the side, top and front objects (or select three named side / top / front)")
            return {'CANCELLED'}
        s, t, f = (object_points(o)[0] for o in obs)
        spec = TV.build_spec(to2d(s, (1, 2)), to2d(t, (1, 0)), to2d(f, (0, 2)), self.stations, self.points)
        make_rig(context, "FromViews", spec)
        return {'FINISHED'}

    def invoke(self, context, event):
        for o in context.selected_objects:
            for k in ('side', 'top', 'front'):
                if k in o.name.lower():
                    setattr(self, k, o.name)
        return self.execute(context)


class LR_OT_join(bpy.types.Operator):
    bl_idname = 'object.loftrig_join'
    bl_label = "Join Part to Host"
    bl_description = ("Quad-clean root join of a part (wing / fin / pylon) into a host (fuselage / hull). Select both rigs; "
                      "the host is found automatically (the non-wing rig). Mirror pair adds the X-mirrored part too. "
                      "Auto-fix refines the host rows when the opening would reach the host's ends")
    bl_options = {'REGISTER', 'UNDO'}
    mirror: BoolProperty(name="Mirror pair (X)", default=True, description="Also join the part mirrored across X (left + right wing)")
    fillet: FloatProperty(name="Fillet clearance", default=0.3, min=0.02, description="How far the part leaves the host before the fillet band ends (m)")
    band: IntProperty(name="Fillet segments", default=4, min=1, max=16, description="Rows in the fillet band between host opening and part")
    margin: IntProperty(name="Host margin cells", default=1, min=0, max=6, description="Extra host cells kept free around the part's footprint")
    auto_fix: BoolProperty(name="Auto-fix", default=True,
                           description="When the opening reaches the host's ends: grow it around the part, drop the margin, or refine the host rows (x2, x3)")

    def execute(self, context):
        sel = [o for o in context.selected_objects if o.loftrig.is_rig or recipe_of(o)]
        act = context.active_object
        if act is not None and (act.loftrig.is_rig or recipe_of(act)) and act not in sel:
            sel.append(act)
        hooks, pylons = [], []
        rigs = []
        for o in sel:                                  # 0.16: joined bodies count as their source rigs
            rc0 = recipe_of(o)
            if rc0:
                hooks += rc0.get('hooks', []); pylons += rc0.get('pylons', [])
                rigs += [_rig(n) for n in recipe_rigs(rc0)]
            elif o.loftrig.is_rig:
                rigs.append(o)
        rigs = [o for i, o in enumerate(rigs) if o not in rigs[:i]]
        if len(rigs) < 2:
            self.report({'ERROR'}, "Select the host rig (fuselage / hull) and the part rig (wing / fin) - two Loftrig rigs"); return {'CANCELLED'}
        specs = {o: spec_of(o) for o in rigs}
        hosts = [o for o in rigs if JN.is_host_like(specs[o])]
        host = hosts[0] if len(hosts) == 1 else (act if act in rigs else rigs[0])
        swapped = host is not act
        parts = [o for o in rigs if o is not host]
        rc = dict(op='PART', host=host.name, parts=[dict(name=o.name, mirror=self.mirror) for o in parts], mirror=self.mirror,
                  fillet=self.fillet, band=self.band, margin=self.margin, auto_fix=self.auto_fix, hooks=hooks, pylons=pylons)
        try:
            bm, info = run_recipe(rc)
        except JN.JoinError as e:
            self.report({'ERROR'}, str(e))
            return {'CANCELLED'}
        old = next((o for o in sel if recipe_of(o)), None)
        ob = write_result(context, rc, bm, dict(info, host=host.name, host_auto=swapped), name=host.name + "_joined", ob=old)
        msg = f"Joined {', '.join(o.name for o in parts)} into {host.name}"
        if swapped:
            msg += " (host found automatically)"
        if info.get('fix') not in (None, 'as asked'):
            msg += f"; auto-fix: {info['fix']}"
        self.report({'INFO'}, msg + " - source rigs kept: Edit Source Rigs / Rejoin")
        return {'FINISHED'}


class LR_OT_check(bpy.types.Operator):
    bl_idname = 'object.loftrig_check'
    bl_label = "Check Quality"
    bl_description = "Quads, poles, manifold, self-intersections and subdivision level 2 - green / amber / red with fixes"
    bl_options = {'REGISTER'}

    def execute(self, context):
        ob = context.active_object
        if not ob or ob.type != 'MESH':
            return {'CANCELLED'}
        bm = bmesh.new()
        bm.from_mesh(ob.data)
        closed = not any(e.is_boundary for e in bm.edges)
        st = QC.mesh_stats(bm, closed)
        sub = QC.subdiv_stats(bpy, bm) if len(bm.faces) < 20000 else None
        lv, items = QC.grade(st, closed, sub)
        bm.free()
        rep = dict(level=lv, quads=st['quad_pct'], tris=st['tris'], ngons=st['ngons'], max_valence=st['max_valence'],
                   selfx=st['self_intersections'], items=items, sub=sub)
        ob['loftrig_check'] = json.dumps(rep)
        ob.loftrig.status = lv
        self.report({'INFO'}, f"{lv}: {st['quad_pct']:.1f}% quads, max valence {st['max_valence']}")
        return {'FINISHED'}


def world_spec(ob):
    spec = spec_of(ob)
    if spec.get('kind') == 'REVOLVE':
        raise NotRig(f"'{ob.name}' is a revolved body and cannot be joined this way. To hang an engine, use Hang Engine on the wing")
    spec['_matrix'] = ob.matrix_world.copy()         # 0.18: location, rotation and scale apply to the sections too, not only the spine
    return spec


def recipe_of(ob):
    """The stored join recipe with the source rigs' present names (0.18: they are kept by reference, so renaming is safe)."""
    try:
        rc = json.loads(ob.get('loftrig_recipe', '')) if ob is not None and ob.get('loftrig_recipe') else None
    except Exception:
        return None
    ren = {s.name: s.ob.name for s in ob.loftrig.sources if s.ob} if rc else {}
    if ren:
        for k in ('host', 'wing'):
            if rc.get(k):
                rc[k] = ren.get(rc[k], rc[k])
        for pt in rc.get('parts', []):
            pt['name'] = ren.get(pt['name'], pt['name'])
        for py in rc.get('pylons', []):
            if py.get('wing'):
                py['wing'] = ren.get(py['wing'], py['wing'])
    return rc


def _show(o, show=True):
    """Show or hide an object; one that was deleted from the scene but is still a source rig is put back when shown."""
    if show and not o.users_collection:
        bpy.context.scene.collection.objects.link(o)
    try:
        o.hide_set(not show)
    except RuntimeError:                              # not in this view layer
        pass


def recipe_rigs(rc):
    names = []
    for k in ('host', 'wing'):
        if rc.get(k):
            names.append(rc[k])
    for pt in rc.get('parts', []):
        names.append(pt['name'] if isinstance(pt, dict) else pt)
    return [n for i, n in enumerate(names) if n not in names[:i]]


def _rig(name):
    o = bpy.data.objects.get(name)
    if o is None or not o.loftrig.is_rig:
        raise NotRig(f"Source rig '{name}' is missing - it was deleted. Undo, or rebuild the join from rigs")
    return o


def rig_behind(ob, want=None):
    """0.16: the rig an operator should work on: the object itself when it is a rig, else the source rig stored in a
    joined body's recipe (want='WING': its wing part, 'HOST': its host)."""
    if ob is None:
        return None
    if ob.loftrig.is_rig and (json.loads(ob.get('loftrig_spec', '{}')).get('spine') or ob.loftrig.spine):
        return ob
    rc = recipe_of(ob)
    if not rc:
        return None
    if want == 'WING':
        for n in recipe_rigs(rc):
            o = bpy.data.objects.get(n)
            if o is not None and o.loftrig.is_rig and json.loads(o.get('loftrig_spec', '{}')).get('template') == 'WING':
                return o
        return None
    o = bpy.data.objects.get(rc.get('host') or rc.get('wing') or '')
    return o if o is not None and o.loftrig.is_rig else None


def _hook_fn(hs, hooks):
    if not hooks:
        return None

    def run(bm, grid, ts):
        hl = LF.Loft(hs)
        for h in hooks:
            if h['op'] == 'CANOPY':
                a_, b_ = hl.spine.at(h['start'])[0], hl.spine.at(h['end'])[0]          # in the host's own space
                ha, hb = hl.f['sy'](h['start']), hl.f['sy'](h['end'])
                cs = TP.canopy((a_.x, a_.y, a_.z + ha * h['lift']), (b_.x, b_.y, b_.z + hb * h['lift']), h['width'], h['height'])
                cs['_matrix'] = hs.get('_matrix')
                JN.conform_join(bm, grid, LF.Loft(cs), h['fillet'], max_reach=h['height'] * 1.5 * hl.scale)
            elif h['op'] == 'BLISTER':
                JN.blister(bm, grid, (h['start'], h['end']), h['half_cols'], h['height'] * hl.scale, ts)
    return run


def _pylon_specs(wl, py, mirror=False):
    P = wl.world_at(py['station'])[0]
    sx = -1.0 if mirror else 1.0
    top = (sx * P.x, P.y, P.z)
    nac_c = (sx * P.x, P.y - py['forward'], P.z - py['drop'] - py['nacelle_diameter'] * 0.05)
    bottom = (sx * P.x, P.y - 0.12, nac_c[2] + py['nacelle_diameter'] * 0.39)
    return (TP.nacelle(py['nacelle_length'], py['nacelle_diameter'], origin=nac_c),
            LF.Loft(TP.pylon(top, bottom, chord=min(0.6 * wl.f['sx'](py['station']) * wl.scale, py['nacelle_length'] * 0.55))))


def run_recipe(rc):
    """0.16: regenerate a joined body from its source rigs and stored parameters. Returns (bm, info)."""
    op = rc['op']
    if op == 'PART':
        hs = world_spec(_rig(rc['host']))
        pss = []
        for pt in rc['parts']:
            ps = world_spec(_rig(pt['name']))
            ps['_mirror'] = pt.get('mirror', rc.get('mirror', True))
            ps['_name'] = pt['name']
            pss.append(ps)
        pylons = rc.get('pylons', [])

        def after(bm, grids):
            out = []
            for py in pylons:
                hit = [g for g in grids if g['part'].spec.get('_name') == py['wing']]
                if not hit:
                    raise JN.JoinError(f"Pylon: wing rig '{py['wing']}' is not a part of this join")
                for g in hit:
                    nac, pyl = _pylon_specs(g['part'], py, g['mirror'])
                    out.append(JN.pylon_into(bm, g['grid'], g['faces'], nac, pyl))
            bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
            return out
        bm, rep, fix, _ = JN.part_join_auto(hs, pss, rc.get('mirror', True), rc.get('fillet', 0.3), rc.get('band', 4), rc.get('margin', 1),
                                            rc.get('auto_fix', True), host_hook=_hook_fn(hs, rc.get('hooks')), after=after if pylons else None)
        return bm, dict(report=rep, fix=fix)
    if op == 'PYLON':
        wl = LF.Loft(world_spec(_rig(rc['wing'])))
        py = rc['pylons'][0]
        nac, pyl = _pylon_specs(wl, py)
        bm, rep = JN.pylon_join(wl, nac, pyl, py.get('mirror', False))
        return bm, dict(report=rep)
    if op in ('CANOPY', 'BLISTER', 'HOOKS'):
        hs = world_spec(_rig(rc['host']))
        bm, grid, ts = LF.build_bmesh(LF.Loft(hs))
        _hook_fn(hs, rc.get('hooks'))(bm, grid, ts)
        return bm, {}
    raise NotRig(f"Unknown join recipe '{op}'")


def write_result(context, rc, bm, info, name=None, ob=None):
    """Create or update the joined body. Source rigs stay (hidden) and keep their stations: Edit Source Rigs / Rejoin."""
    if ob is None:
        me = bpy.data.meshes.new(name)
        ob = bpy.data.objects.new(name, me)
        context.collection.objects.link(ob)
    KP.write_mesh(ob, bm, smooth=True)
    bm.free()
    ob['loftrig_recipe'] = json.dumps(rc)
    ob['loftrig_join'] = json.dumps(info, default=str)
    link_sources(ob, rc)
    for s in ob.loftrig.sources:
        _show(s.ob, False)
        if s.ob.loftrig.spine:
            _show(s.ob.loftrig.spine, False)
    _show(ob)
    for o in context.selected_objects:
        o.select_set(False)
    ob.select_set(True)
    context.view_layer.objects.active = ob
    bpy.ops.object.loftrig_check()
    return ob


def link_sources(ob, rc):
    """Reference a joined body's source rigs, and the body from each rig."""
    src = ob.loftrig.sources
    src.clear()
    for n in recipe_rigs(rc):
        o = bpy.data.objects.get(n)
        if o is not None:
            it = src.add()
            it.name, it.ob = n, o
            o.loftrig.result = ob
            o['loftrig_result'] = ob.name


def rejoin(context, ob):
    rc = recipe_of(ob)
    bm, info = run_recipe(rc)
    return write_result(context, rc, bm, info, ob=ob)


def _target_result(context):
    ob = context.active_object
    if ob is None:
        return None
    if recipe_of(ob):
        return ob
    r = ob.loftrig.result or (bpy.data.objects.get(ob.get('loftrig_result', '')) if ob.get('loftrig_result') else None)
    return r if r is not None and r.users_collection and recipe_of(r) else None


class LR_OT_edit_sources(bpy.types.Operator):
    bl_idname = 'object.loftrig_edit_sources'
    bl_label = "Edit Source Rigs"
    bl_description = "Show the rigs this joined body was made from (stations, spine, profiles stay editable) and hide the joined body; Rejoin regenerates it"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        ob = _target_result(context)
        if ob is None:
            self.report({'ERROR'}, "Select a joined body (made by Join Part to Host, Hang Engine, Canopy or Blister)"); return {'CANCELLED'}
        rc = recipe_of(ob)
        if context.object and context.object.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        rigs = [_rig(n) for n in recipe_rigs(rc)]
        for o in context.selected_objects:
            o.select_set(False)
        for o in rigs:
            _show(o); o.select_set(True)
        _show(ob, False)
        context.view_layer.objects.active = rigs[0]
        self.report({'INFO'}, f"Editing {', '.join(o.name for o in rigs)} - click Rejoin when done")
        return {'FINISHED'}


class LR_OT_rejoin(bpy.types.Operator):
    bl_idname = 'object.loftrig_rejoin'
    bl_label = "Rejoin"
    bl_description = "Regenerate the joined body from its source rigs and stored join settings (run from the joined body or any of its rigs)"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        ob = _target_result(context)
        if ob is None:
            self.report({'ERROR'}, "Select a joined body or one of its source rigs"); return {'CANCELLED'}
        if context.object and context.object.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        rejoin(context, ob)
        self.report({'INFO'}, f"Rejoined {ob.name}")
        return {'FINISHED'}


class LR_OT_pylon_join(bpy.types.Operator):
    bl_idname = 'object.loftrig_pylon_join'
    bl_label = "Hang Engine (Pylon Join)"
    bl_description = "Active = wing rig. Adds a pylon loft and a nacelle under the wing and joins wing, pylon and nacelle quad-clean"
    bl_options = {'REGISTER', 'UNDO'}
    station: FloatProperty(name="Span position", default=0.4, min=0.15, max=0.85)
    drop: FloatProperty(name="Drop", default=1.12, min=0.3, max=3.0)
    forward: FloatProperty(name="Forward", default=0.22, min=-2, max=2)
    nacelle_length: FloatProperty(name="Nacelle length", default=2.6, min=0.5)
    nacelle_diameter: FloatProperty(name="Nacelle diameter", default=0.8, min=0.1)
    mirror: BoolProperty(name="Mirror (X)", default=False,
                         description="Mirror the wing, pylon and engine; use when the wing root sits off the centre plane")

    def execute(self, context):
        act = context.active_object
        py = dict(station=self.station, drop=self.drop, forward=self.forward, nacelle_length=self.nacelle_length,
                  nacelle_diameter=self.nacelle_diameter, mirror=self.mirror)
        res = act if recipe_of(act) else None
        wing = rig_behind(act, 'WING')
        if wing is None:
            self.report({'ERROR'}, "Make a wing rig active, or a joined body that contains a wing (Join Part to Host)"); return {'CANCELLED'}
        if res is not None and recipe_of(res)['op'] == 'PART':
            rc = recipe_of(res)                       # 0.16: the engine goes onto the wing inside the joined body
            py['wing'] = wing.name
            rc.setdefault('pylons', []).append(py)
            bm, info = run_recipe(rc)
            write_result(context, rc, bm, info, ob=res)
            self.report({'INFO'}, f"Engine hung under {wing.name} inside {res.name}")
            return {'FINISHED'}
        if json.loads(wing.get('loftrig_spec', '{}')).get('template') != 'WING':
            self.report({'ERROR'}, f"'{wing.name}' is not a wing rig - make the wing (or the joined body) active"); return {'CANCELLED'}
        py['wing'] = wing.name
        rc = dict(op='PYLON', wing=wing.name, pylons=[py])
        bm, info = run_recipe(rc)
        write_result(context, rc, bm, info, name=wing.name + "_engine")
        return {'FINISHED'}


class LR_OT_canopy_join(bpy.types.Operator):
    bl_idname = 'object.loftrig_canopy_join'
    bl_label = "Canopy / Cabin Join"
    bl_description = "Active = host rig. Builds a canopy loft along the top and conforms the host onto it (quad-clean, filleted)"
    bl_options = {'REGISTER', 'UNDO'}
    start: FloatProperty(name="Start", default=0.14, min=0, max=1)
    end: FloatProperty(name="End", default=0.44, min=0, max=1)
    width: FloatProperty(name="Width", default=0.95, min=0.05)
    height: FloatProperty(name="Height", default=0.55, min=0.02)
    lift: FloatProperty(name="Seat height", default=0.42, description="Canopy spine height as a fraction of the host's local height")
    fillet: IntProperty(name="Fillet cells", default=2, min=0, max=6)

    def execute(self, context):
        h = dict(op='CANOPY', start=self.start, end=self.end, width=self.width, height=self.height, lift=self.lift, fillet=self.fillet)
        return _apply_hook(self, context, h, "_canopy")


def _apply_hook(op, context, h, suffix):
    act = context.active_object
    res = act if recipe_of(act) else None
    if res is not None and recipe_of(res)['op'] in ('PART', 'HOOKS', 'CANOPY', 'BLISTER'):
        rc = recipe_of(res)                           # 0.16: applied to the host inside the joined body
        rc.setdefault('hooks', []).append(h)
        bm, info = run_recipe(rc)
        write_result(context, rc, bm, info, ob=res)
        return {'FINISHED'}
    host = rig_behind(act, 'HOST')
    if host is None:
        op.report({'ERROR'}, "Make a host rig (fuselage / hull) or a joined body active"); return {'CANCELLED'}
    rc = dict(op='HOOKS', host=host.name, hooks=[h])
    bm, info = run_recipe(rc)
    write_result(context, rc, bm, info, name=host.name + suffix)
    return {'FINISHED'}


class LR_OT_blister(bpy.types.Operator):
    bl_idname = 'object.loftrig_blister'
    bl_label = "Canopy Blister"
    bl_description = "Active = host rig. Raises a smooth bump (canopy / hump) on a band of host cells; topology unchanged, so quad-clean"
    bl_options = {'REGISTER', 'UNDO'}
    start: FloatProperty(name="Start", default=0.1, min=0, max=1)
    end: FloatProperty(name="End", default=0.32, min=0, max=1)
    half_cols: IntProperty(name="Half width (columns)", default=4, min=1, max=32)
    height: FloatProperty(name="Height", default=0.32)

    def execute(self, context):
        h = dict(op='BLISTER', start=self.start, end=self.end, half_cols=self.half_cols, height=self.height)
        return _apply_hook(self, context, h, "_blister")


def _car_body(context):
    ob = context.active_object
    if ob is None or ob.type != 'MESH' or not ob.get('loftrig_spec'):
        return None, None
    spec = json.loads(ob['loftrig_spec'])
    if spec.get('template') != 'CAR' or not spec.get('package'):
        return None, None
    return ob, spec


def _collection(context, name):
    col = bpy.data.collections.get(name)
    if col is None:
        col = bpy.data.collections.new(name)
        context.scene.collection.children.link(col)
    return col


def _mat(name, col):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color = (*col, 1.0)
    return m


class LR_OT_package_apply(bpy.types.Operator):
    bl_idname = 'object.loftrig_package_apply'
    bl_label = "Regenerate from Package"
    bl_description = "Rebuild the car body from its hard points (stations, envelopes, zones, panels)"
    bl_options = {'REGISTER', 'UNDO'}
    reset: BoolProperty(name="Reset to preset defaults", default=False, options={'SKIP_SAVE'})
    keep_edits: BoolProperty(name="Keep station edits", default=True, options={'SKIP_SAVE'},
                             description="Carry hand-made station and spine changes onto the new shape; off = the pure package shape")

    def execute(self, context):
        ob, spec = _car_body(context)
        if ob is None:
            self.report({'ERROR'}, "Select a Loftrig car body")
            return {'CANCELLED'}
        if self.reset or not ob.loftrig_package.preset:
            fill_package(ob, spec.get('preset', 'SALOON'), None if self.reset else spec.get('package'))
        apply_package(ob, keep_edits=self.keep_edits and not self.reset)
        return {'FINISHED'}


class LR_OT_split_panels(bpy.types.Operator):
    bl_idname = 'object.loftrig_split_panels'
    bl_label = "Split Panels"
    bl_description = "Each body panel as its own object, shrunk by the shut gap, with a return flange"
    bl_options = {'REGISTER', 'UNDO'}
    gap: FloatProperty(name="Shut gap (cell fraction)", default=0.18, min=0.02, max=0.45)
    flange: FloatProperty(name="Return flange", default=0.02, min=0.0, max=0.08)

    def execute(self, context):
        from . import panels as PN
        ob, spec = _car_body(context)
        if ob is None:
            self.report({'ERROR'}, "Select a Loftrig car body")
            return {'CANCELLED'}
        spec = dict(spec_of(ob), shut_lines=False)          # 0.18: spec_of = with the station edits
        bm = build_from_spec(spec)
        if bm.faces.layers.int.get('lr_panel') is None:
            self.report({'ERROR'}, "This body has no panels")
            return {'CANCELLED'}
        parts = PN.split(bm, self.gap, self.flange)
        KP.drop_stale(ob, 'PANELS', parts)
        col = _collection(context, ob.name + "_panels")
        for nm, pb in parts.items():
            k = PN.ID[nm]
            for f in pb.faces:
                f.material_index = 0
            o = KP.part_object(col, ob, 'PANELS', nm, f"{ob.name}_{nm}", pb, [_mat('LR_panel_' + nm, PN.COLOURS[k])])
            o.matrix_world = ob.matrix_world.copy()
            pb.free()
        bm.free()
        ob.hide_set(True)
        return {'FINISHED'}


class LR_OT_structure(bpy.types.Operator):
    bl_idname = 'object.loftrig_structure_guide'
    bl_label = "Structure Guide (BIW)"
    bl_description = "Sills, pillars, roof rails, header, cowl, crossmembers and lamp cavities from the hard points, plus hard-point markers"
    bl_options = {'REGISTER', 'UNDO'}
    markers: BoolProperty(name="Hard-point markers", default=True)

    def execute(self, context):
        from . import structure as SG, package as PK
        ob, spec = _car_body(context)
        if ob is None:
            self.report({'ERROR'}, "Select a Loftrig car body")
            return {'CANCELLED'}
        spec = spec_of(ob)
        body = build_from_spec(spec)
        parts, H = SG.build(spec, body)
        KP.drop_stale(ob, 'STRUCTURE', parts)
        col = _collection(context, ob.name + "_structure")
        m = _mat('LR_structure', (0.85, 0.3, 0.2))
        for nm, pb in parts.items():
            o = KP.part_object(col, ob, 'STRUCTURE', nm, f"{ob.name}_{nm}", pb, [m], smooth=False)
            o.matrix_world = ob.matrix_world.copy()
            pb.free()
        pts = PK.markers(spec.get('preset', 'SALOON'), spec['package']) if self.markers else {}
        KP.drop_stale(ob, 'MARKERS', pts)
        if pts:
            for nm, co in pts.items():
                e = KP.part_object(col, ob, 'MARKERS', nm, f"HP_{nm}", None)
                e.empty_display_type = 'SPHERE'
                e.empty_display_size = 0.04
                e.location = ob.matrix_world @ Vector(co)
        body.free()
        return {'FINISHED'}


class LR_OT_add_mirrors(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_mirrors'
    bl_label = "Add Door Mirrors"
    bl_description = "Housing, glass and stalk on the door sail at the A-pillar base, both sides"
    bl_options = {'REGISTER', 'UNDO'}
    size: FloatProperty(name="Size", default=1.0, min=0.5, max=2.0)

    def execute(self, context):
        from . import structure as SG
        ob, spec = _car_body(context)
        if ob is None:
            self.report({'ERROR'}, "Select a Loftrig car body")
            return {'CANCELLED'}
        spec = spec_of(ob)
        body = build_from_spec(spec)
        col = _collection(context, ob.name + "_parts")
        mats = {'housing': _mat('LR_mirror_housing', (0.2, 0.2, 0.22)), 'glass': _mat('LR_mirror_glass', (0.7, 0.85, 0.95)),
                'stalk': _mat('LR_mirror_stalk', (0.15, 0.15, 0.16))}
        for side in (1, -1):
            parts, mnt = SG.mirror(spec, body, side, self.size)
            for nm, pb in parts.items():
                o = KP.part_object(col, ob, 'MIRRORS', f"{'R' if side > 0 else 'L'}_{nm}", f"Mirror_{'R' if side > 0 else 'L'}_{nm}", pb, [mats[nm]])
                o.matrix_world = ob.matrix_world.copy()
                pb.free()
        body.free()
        return {'FINISHED'}


class LR_PT_package(bpy.types.Panel):
    bl_label = "Package"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Loftrig"

    @classmethod
    def poll(cls, context):
        ob = context.active_object
        return ob is not None and bool(ob.get('loftrig_spec')) and '"package"' in ob.get('loftrig_spec', '')

    def draw(self, context):
        from . import package as PK
        pk = context.active_object.loftrig_package
        L = self.layout
        L.prop(pk, 'auto')
        groups = [("Wheels", ['wheelbase', 'track_f', 'track_r', 'tyre_r', 'overhang_f', 'overhang_r', 'clearance']),
                  ("Occupant / cowl", ['hpoint_x', 'hpoint_z', 'cowl_z', 'dash_to_axle']),
                  ("Greenhouse", ['belt', 'roof_h', 'ws_rake', 'bl_rake', 'tumblehome']),
                  ("Pillars", ['b_pillar', 'c_pillar', 'd_pillar'])]
        for title, keys in groups:
            b = L.box()
            b.label(text=title)
            col = b.column(align=True)
            for k in keys:
                col.prop(pk, k)
        b = L.box()
        b.label(text="Panels and parts")
        b.prop(pk, 'doors')
        b.prop(pk, 'shut_lines')
        b.prop(pk, 'shut_gap_mm')
        b.prop(pk, 'glass')
        b.prop(pk, 'face_style_front'); b.prop(pk, 'face_style_rear')
        b.prop(pk, 'grille_shape')
        b.prop(pk, 'tail_full_width')
        b.prop(pk, 'lamps')
        b.prop(pk, 'colour')
        b.operator('object.loftrig_package_apply', icon='FILE_REFRESH')
        b.operator('object.loftrig_package_apply', text="Discard Station Edits", icon='LOOP_BACK').keep_edits = False
        b.operator('object.loftrig_split_panels', icon='MOD_EXPLODE')
        b.operator('object.loftrig_structure_guide', icon='MOD_WIREFRAME')
        b.operator('object.loftrig_add_mirrors', icon='MOD_MIRROR')
        b.operator('object.loftrig_zone_op', icon='FACESEL')


ICON = {'GREEN': 'CHECKMARK', 'AMBER': 'ERROR', 'RED': 'CANCEL'}


class LR_PT_panel(bpy.types.Panel):
    bl_label = "Loftrig"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Loftrig"

    def draw(self, context):
        L = self.layout
        col = L.column(align=True)
        col.operator_menu_enum('object.loftrig_add_template', 'template', text="Add Template", icon='ADD')
        col.operator_menu_enum('object.loftrig_add_line_car', 'kind', text="Add Whole Car", icon='AUTO')
        if LG.root_of(context.active_object):
            col.operator('object.loftrig_rebuild_lines', icon='FILE_REFRESH')
        col.operator('object.loftrig_three_view', icon='VIEW_ORTHO')
        col.operator('object.loftrig_join', icon='MOD_BOOLEAN')
        col.operator('object.loftrig_pylon_join', icon='MOD_ARRAY')
        col.operator('object.loftrig_canopy_join', icon='MESH_UVSPHERE')
        col.operator('object.loftrig_blister', icon='SPHERECURVE')
        col.operator('object.loftrig_add_wheel', icon='MESH_TORUS')
        col.prop(context.scene, 'loftrig_overlay')
        ob = context.active_object
        if not ob:
            return
        if not ob.loftrig.is_rig and (ob.parent and ob.parent.loftrig.is_rig):
            L.operator('object.loftrig_back_to_rig', icon='LOOP_BACK')
        rc_ = recipe_of(ob)
        res_ = _target_result(context)
        if res_:
            jb = L.box()
            jb.label(text=(f"Joined body from: {', '.join(recipe_rigs(rc_))}" if rc_ else f"Source rig of: {res_.name}"), icon='LINKED')
            r_ = jb.row(align=True)
            r_.operator('object.loftrig_edit_sources', icon='EDITMODE_HLT')
            r_.operator('object.loftrig_rejoin', icon='FILE_REFRESH')
        p = ob.loftrig
        if p.is_rig and json.loads(ob.get('loftrig_spec', '{}')).get('kind') == 'REVOLVE':
            b = L.box()
            b.prop(p, 'live')
            r = b.row(align=True)
            r.prop(p, 'points')
            r.prop(p, 'segments')
            b.operator('object.loftrig_rebuild', icon='FILE_REFRESH')
        elif p.is_rig:
            b = L.box()
            b.prop(p, 'live')
            b.prop(p, 'spine')
            b.prop(p, 'profile_a')
            b.prop(p, 'profile_b')
            r = b.row(align=True)
            r.prop(p, 'points')
            r.prop(p, 'segments')
            r = b.row(align=True)
            r.prop(p, 'cap_start')
            r.prop(p, 'cap_end')
            b.prop(p, 'symmetric')
            b.prop(p, 'support')
            r = b.row(align=True)
            r.operator('object.loftrig_select_spine', icon='CURVE_DATA')
            r.operator('object.loftrig_sync_stations', icon='FILE_REFRESH', text="Sync from Mesh")
            b.label(text="Stations (active = yellow ring in the viewport)")
            if ob.mode == 'EDIT':
                k = _edit_selected_station(ob)
                if k is not None:
                    b.label(text=f"Selected loop = station #{k}", icon='RESTRICT_SELECT_OFF')
            b.template_list('LR_UL_stations', '', p, 'stations', p, 'active_station', rows=4)
            if 0 <= p.active_station < len(p.stations):
                s = p.stations[p.active_station]
                sb = b.box()
                r = sb.row(align=True)
                r.prop(s, 't', text=f"#{p.active_station} t")
                r.prop(s, 'blend', text="Blend A-B")
                r = sb.row(align=True)
                r.prop(s, 'sx')
                r.prop(s, 'sy')
                r = sb.row(align=True)
                r.enabled = not p.symmetric
                r.prop(s, 'twist')
                r.prop(s, 'ox', text="Offset X")
                sb.prop(s, 'oy', text="Offset Y (up)")
                sb.operator('object.loftrig_select_station', icon='EDGESEL')
            r = b.row(align=True)
            r.operator('object.loftrig_add_station', icon='ADD')
            r.operator('object.loftrig_remove_station', icon='REMOVE')
            if json.loads(ob.get('loftrig_spec', '{}')).get('template') == 'CAR':
                wb = b.box()
                wb.prop(p, 'wheels')
                if p.wheels:
                    r_ = wb.row(align=True); r_.prop(p, 'wheel_diameter'); r_.prop(p, 'wheel_width')
                    r_ = wb.row(align=True); r_.prop(p, 'wheel_style', text=""); r_.prop(p, 'wheel_spokes')
                    wb.prop(p, 'wheel_offset')
                    wb.operator('object.loftrig_car_wheels', icon='FILE_REFRESH')
                wb.operator('object.loftrig_fit_wheels', icon='MESH_TORUS')
            b.operator('object.loftrig_rebuild', icon='FILE_REFRESH')
        q = L.box()
        q.operator('object.loftrig_check', icon='VIEWZOOM')
        if p.status:
            row = q.row()
            row.alert = p.status == 'RED'
            row.label(text=f"Quality: {p.status.title()}", icon=ICON.get(p.status, 'INFO'))
        data = ob.get('loftrig_check')
        if data:
            d = json.loads(data)
            q.label(text=f"{d['quads']:.1f}% quads · {d['tris']} tris · {d['ngons']} n-gons · max valence {d['max_valence']}")
            for lv, msg, fix in d['items']:
                r = q.row()
                r.alert = lv == 'RED'
                r.label(text=msg, icon=ICON[lv])
                q.label(text="Fix: " + fix)


def _edit_selected_station(ob):
    """Station index of the selected verts in Edit Mode (all selected verts on one station loop), else None."""
    try:
        em = bmesh.from_edit_mesh(ob.data)
    except Exception:
        return None
    lay = em.verts.layers.int.get('lr_station')
    if lay is None:
        return None
    ks = {v[lay] for v in em.verts if v.select}
    return next(iter(ks)) - 1 if len(ks) == 1 and next(iter(ks)) > 0 else None


def _sync_poll():
    """0.15: Edit Mode selection of a station loop makes that station active in the list (and yellow in the viewport)."""
    try:
        ob = bpy.context.view_layer.objects.active
        if ob is not None and ob.mode == 'EDIT' and getattr(ob, 'loftrig', None) and ob.loftrig.is_rig:
            k = _edit_selected_station(ob)
            if k is not None and k != ob.loftrig.active_station and k < len(ob.loftrig.stations):
                ob.loftrig.active_station = k
    except Exception:
        pass
    return 0.25


STATS = dict(rebuilds=0, handler_calls=0, errors=0)
_last_fp = {}


def _fingerprint(ob):
    """Hash of the rig's live inputs: spine points relative to the rig, and profile shapes."""
    p = ob.loftrig
    out = []
    for x in (p.spine, p.profile_a, p.profile_b):
        if x is None:
            out.append(None)
            continue
        try:
            pts, closed = object_points(x, spine_matrix(ob, x) if x == p.spine else None)
        except Exception:
            out.append('err')
            continue
        out.append((closed, tuple((round(v.x, 5), round(v.y, 5), round(v.z, 5)) for v in pts)))
    return hash(tuple(out))


_pending = set()
_claims = set()


def _flush():
    claims = list(_claims)
    _claims.clear()
    for n in claims:
        ob = bpy.data.objects.get(n)
        if ob is not None and claim_spine(ob):
            _last_fp[ob.name] = _fingerprint(ob)
    names = list(_pending)
    _pending.clear()
    for n in names:
        ob = bpy.data.objects.get(n)
        if ob is None or not ob.loftrig.is_rig:
            continue
        try:
            rebuild(ob)
            STATS['rebuilds'] += 1
        except Exception as e:
            STATS['errors'] += 1
            ob.loftrig.status, ob.loftrig.message = 'RED', str(e)[:200]
    return None


@bpy.app.handlers.persistent
def _spine_watch(scene, depsgraph):
    """Live rebuild when a spine or profile object (or its curve / mesh data, or its transform) changes.
    Rebuilds are queued and run once per change burst (a timer in the UI, immediately in background mode);
    a rig's own mesh update never re-triggers it."""
    STATS['handler_calls'] += 1
    if _busy:
        return
    changed = set()
    for u in depsgraph.updates:
        idd = u.id
        if isinstance(idd, bpy.types.Object):
            changed.add(('O', idd.name))
        elif isinstance(idd, (bpy.types.Curve, bpy.types.Mesh, bpy.types.GreasePencil)):
            changed.add(('D', idd.name))
    if not changed:
        return
    for ob in scene.objects:
        p = getattr(ob, 'loftrig', None)
        if p and p.is_rig and p.spine and shares_spine(ob):      # 0.18: a fresh duplicate gets its own spine before anything edits it
            _claims.add(ob.name)
            continue
        if not (p and p.is_rig and p.live) or ob.name in _busy:
            continue
        for x in (p.spine, p.profile_a, p.profile_b):
            if x and (('O', x.name) in changed or (x.data and ('D', x.data.name) in changed)):
                fp = _fingerprint(ob)
                if fp != _last_fp.get(ob.name):        # only real input changes rebuild (parenting echoes do not)
                    _last_fp[ob.name] = fp
                    _pending.add(ob.name)
                break
    if not (_pending or _claims):
        return
    if bpy.app.background:
        _flush()
    elif not bpy.app.timers.is_registered(_flush):
        bpy.app.timers.register(_flush, first_interval=0.05)




# ---------------------------------------------------------------------------
# 0.17: Armour, Helmets & Equipment (Weapons + Breacher Shield)
# ---------------------------------------------------------------------------
class LR_OT_add_helmet(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_helmet'
    bl_label = "Add Helmet"
    bl_description = "Add a quad-clean sci-fi helmet (Tactical Field or Heavy Breacher) with recessed visor, chin respirator and toggleable side pods"
    bl_options = {'REGISTER', 'UNDO'}

    preset: EnumProperty(name="Preset", items=[
        ('TACTICAL', "Tactical Field", "Rounded domed helmet with flared side/rear brim, wide recessed visor and dual filter canisters"),
        ('HEAVY', "Heavy Breacher", "Armoured domed helmet with central crest, angular brow ridge, narrow visor slit and side ear pods"),
    ], default='TACTICAL', description="Helmet design preset")
    width: FloatProperty(name="Width", default=0.23, min=0.18, max=0.34, unit='LENGTH', description="Helmet shell width in metres")
    depth: FloatProperty(name="Depth", default=0.26, min=0.20, max=0.38, unit='LENGTH', description="Helmet shell front-to-back depth in metres")
    visor_height: FloatProperty(name="Visor Height", default=0.062, min=0.025, max=0.11, unit='LENGTH', description="Vertical height of the recessed visor opening")
    brim_flare: FloatProperty(name="Brim Flare", default=0.018, min=0.0, max=0.05, unit='LENGTH', description="Outward flare of the side and rear helmet brim")
    respirator: BoolProperty(name="Chin Respirator", default=True, description="Include the front chin respirator / gas-mask snout")
    side_pods: BoolProperty(name="Side Pods", default=True, description="Include dual filter canisters (Tactical) or armoured ear pods (Heavy)")

    def execute(self, context):
        from . import gear as GR
        parts = GR.build_helmet_parts(preset=self.preset, width=self.width, depth=self.depth,
                                      visor_height=self.visor_height, brim_flare=self.brim_flare,
                                      respirator=self.respirator, side_pods=self.side_pods)
        meta = dict(kind='HELMET', preset=self.preset, width=self.width, depth=self.depth,
                    visor_height=self.visor_height, brim_flare=self.brim_flare,
                    respirator=self.respirator, side_pods=self.side_pods)
        root, obs = GR.spawn_parts(bpy, context, f"Helmet_{self.preset.title()}", parts, location=context.scene.cursor.location, meta=meta)
        self.report({'INFO'}, f"Added {root.name} ({len(obs)} quad-clean parts)")
        return {'FINISHED'}


class LR_OT_add_armour_piece(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_armour_piece'
    bl_label = "Add Armour Piece"
    bl_description = "Add an individual quad-clean sci-fi armour piece (Cuirass, Pauldrons, Bracers or Greaves & Knee Pads)"
    bl_options = {'REGISTER', 'UNDO'}

    piece: EnumProperty(name="Piece", items=[
        ('CUIRASS', "Chest Cuirass", "Contoured torso shell with bevelled front chest plate, back plate, gorget collar and belt"),
        ('PAULDRONS', "Pauldrons (Pair)", "Mirrored pair of curved domed shoulder pauldrons with optional layered trim"),
        ('BRACERS', "Forearm Bracers (Pair)", "Mirrored pair of tapered ergonomic forearm bracers with flared cuffs"),
        ('GREAVES', "Shin Greaves & Knees (Pair)", "Mirrored pair of contoured shin greaves with ankle flare and separate knee pads"),
    ], default='CUIRASS', description="Armour piece to generate")
    preset: EnumProperty(name="Preset", items=[
        ('MEDIUM', "Medium Tactical", "Olive/tan medium tactical armour proportions"),
        ('HEAVY', "Heavy Power", "Red heavy power-armour proportions with thicker plates"),
    ], default='MEDIUM', description="Armour weight class preset")
    thickness: FloatProperty(name="Plate Thickness", default=0.014, min=0.005, max=0.035, unit='LENGTH', description="Shell wall thickness in metres")
    flare: FloatProperty(name="Edge Flare", default=0.020, min=0.0, max=0.055, unit='LENGTH', description="Outward flare at pauldron rims or bracer/greave cuffs")
    layered_trim: BoolProperty(name="Layered Trim", default=True, description="Add raised dark trim bands on pauldrons")

    def execute(self, context):
        from . import gear as GR
        if self.piece == 'CUIRASS':
            parts = GR.build_cuirass_parts(preset=self.preset, plate_thickness=self.thickness)
        elif self.piece == 'PAULDRONS':
            parts = GR.build_pauldron_parts(preset=self.preset, flare=self.flare, thickness=self.thickness, layered_trim=self.layered_trim)
        elif self.piece == 'BRACERS':
            parts = GR.build_bracer_parts(preset=self.preset, cuff_flare=self.flare, thickness=self.thickness)
        else:
            parts = GR.build_greave_parts(preset=self.preset, ankle_flare=self.flare, thickness=self.thickness)
        meta = dict(kind=self.piece, preset=self.preset, thickness=self.thickness, flare=self.flare, layered_trim=self.layered_trim)
        root, obs = GR.spawn_parts(bpy, context, f"{self.piece.title()}_{self.preset.title()}", parts, location=context.scene.cursor.location, meta=meta)
        self.report({'INFO'}, f"Added {root.name} ({len(obs)} quad-clean parts)")
        return {'FINISHED'}


class LR_OT_add_armour_set(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_armour_set'
    bl_label = "Add Full Armour Set"
    bl_description = "Spawn a complete human-proportioned (~1.80 m) armour set (Helmet, Cuirass, Pauldrons, Bracers, Knee Pads and Greaves) facing -Y"
    bl_options = {'REGISTER', 'UNDO'}

    preset: EnumProperty(name="Preset", items=[
        ('MEDIUM', "Medium Tactical", "Complete olive/tan tactical trooper armour set (~1.80 m)"),
        ('HEAVY', "Heavy Power", "Complete red heavy power-armour breacher set (~1.80 m)"),
    ], default='MEDIUM', description="Armour set preset")

    def execute(self, context):
        from . import gear as GR
        root, obs = GR.spawn_armour_set(bpy, context, preset=self.preset, location=context.scene.cursor.location)
        self.report({'INFO'}, f"Added {root.name} ({len(obs)} quad-clean parts, ~1.80 m human proportions)")
        return {'FINISHED'}


class LR_OT_add_rifle(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_rifle'
    bl_label = "Add Sci-Fi Rifle"
    bl_description = "Add a modular quad-clean sci-fi assault rifle (receiver, handguard, barrel, top rail, magazine, grip, trigger guard and stock)"
    bl_options = {'REGISTER', 'UNDO'}

    length: FloatProperty(name="Length", default=0.80, min=0.55, max=1.15, unit='LENGTH', description="Overall rifle length in metres")
    receiver_chunkiness: FloatProperty(name="Receiver Chunkiness", default=1.0, min=0.65, max=1.50, description="Cross-section bulk multiplier for receiver and furniture")
    barrel_length: FloatProperty(name="Barrel Length", default=0.28, min=0.14, max=0.50, unit='LENGTH', description="Forward handguard and barrel assembly length in metres")
    top_rail: BoolProperty(name="Top Rail", default=True, description="Include the full-length top accessory rail")

    def execute(self, context):
        from . import gear as GR
        parts = GR.build_rifle_parts(length=self.length, receiver_chunkiness=self.receiver_chunkiness,
                                     barrel_length=self.barrel_length, top_rail=self.top_rail)
        meta = dict(kind='RIFLE', length=self.length, receiver_chunkiness=self.receiver_chunkiness,
                    barrel_length=self.barrel_length, top_rail=self.top_rail)
        root, obs = GR.spawn_parts(bpy, context, "SciFi_Rifle", parts, location=context.scene.cursor.location, meta=meta)
        self.report({'INFO'}, f"Added {root.name} ({len(obs)} quad-clean parts)")
        return {'FINISHED'}


class LR_OT_add_pistol(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_pistol'
    bl_label = "Add Sci-Fi Pistol"
    bl_description = "Add a modular quad-clean sci-fi pistol (chamfered slide, frame, barrel, angled grip, trigger guard and optional under-barrel rail)"
    bl_options = {'REGISTER', 'UNDO'}

    barrel_length: FloatProperty(name="Barrel Length", default=0.125, min=0.08, max=0.20, unit='LENGTH', description="Forward barrel and slide length in metres")
    slide_height: FloatProperty(name="Slide Height", default=0.038, min=0.024, max=0.058, unit='LENGTH', description="Vertical height of the chamfered upper slide")
    grip_angle: FloatProperty(name="Grip Angle", default=15.0, min=5.0, max=28.0, description="Rearward rake angle of the pistol grip in degrees")
    under_rail: BoolProperty(name="Under-Barrel Rail", default=True, description="Include the compact under-barrel accessory rail")

    def execute(self, context):
        from . import gear as GR
        parts = GR.build_pistol_parts(barrel_length=self.barrel_length, slide_height=self.slide_height,
                                      grip_angle=self.grip_angle, under_rail=self.under_rail)
        meta = dict(kind='PISTOL', barrel_length=self.barrel_length, slide_height=self.slide_height,
                    grip_angle=self.grip_angle, under_rail=self.under_rail)
        root, obs = GR.spawn_parts(bpy, context, "SciFi_Pistol", parts, location=context.scene.cursor.location, meta=meta)
        self.report({'INFO'}, f"Added {root.name} ({len(obs)} quad-clean parts)")
        return {'FINISHED'}


class LR_OT_add_shield(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_shield'
    bl_label = "Add Breacher Shield"
    bl_description = "Add a quad-clean Heavy Breacher / Riot Shield with perimeter armour frame, recessed viewport + glass, rear grip bar and forearm brace"
    bl_options = {'REGISTER', 'UNDO'}

    height: FloatProperty(name="Height", default=1.22, min=0.85, max=1.55, unit='LENGTH', description="Overall shield height in metres")
    width: FloatProperty(name="Width", default=0.58, min=0.40, max=0.85, unit='LENGTH', description="Overall shield width in metres")
    thickness: FloatProperty(name="Thickness", default=0.045, min=0.022, max=0.085, unit='LENGTH', description="Armour slab thickness in metres")
    viewport_width: FloatProperty(name="Viewport Width", default=0.28, min=0.14, max=0.45, unit='LENGTH', description="Horizontal width of the upper viewport opening")
    viewport_height: FloatProperty(name="Viewport Height", default=0.085, min=0.045, max=0.16, unit='LENGTH', description="Vertical height of the upper viewport opening")

    def execute(self, context):
        from . import gear as GR
        parts = GR.build_shield_parts(height=self.height, width=self.width, thickness=self.thickness,
                                      viewport_width=self.viewport_width, viewport_height=self.viewport_height)
        meta = dict(kind='SHIELD', height=self.height, width=self.width, thickness=self.thickness,
                    viewport_width=self.viewport_width, viewport_height=self.viewport_height)
        root, obs = GR.spawn_parts(bpy, context, "Breacher_Shield", parts, location=context.scene.cursor.location, meta=meta)
        self.report({'INFO'}, f"Added {root.name} ({len(obs)} quad-clean parts)")
        return {'FINISHED'}


class LR_PT_gear(bpy.types.Panel):
    bl_label = "Armour & Gear"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Loftrig"

    def draw(self, context):
        L = self.layout
        b = L.box()
        b.label(text="Helmets", icon='USER')
        r = b.row(align=True)
        op = r.operator('object.loftrig_add_helmet', text="Tactical Field")
        op.preset = 'TACTICAL'
        op = r.operator('object.loftrig_add_helmet', text="Heavy Breacher")
        op.preset = 'HEAVY'

        b = L.box()
        b.label(text="Armour Sets (~1.80 m)", icon='ARMATURE_DATA')
        r = b.row(align=True)
        op = r.operator('object.loftrig_add_armour_set', text="Medium Tactical")
        op.preset = 'MEDIUM'
        op = r.operator('object.loftrig_add_armour_set', text="Heavy Power")
        op.preset = 'HEAVY'
        b.operator_menu_enum('object.loftrig_add_armour_piece', 'piece', text="Add Single Piece", icon='ADD')

        b = L.box()
        b.label(text="Weapons & Shield", icon='MOD_SOLIDIFY')
        col = b.column(align=True)
        col.operator('object.loftrig_add_rifle', icon='ADD')
        col.operator('object.loftrig_add_pistol', icon='ADD')
        col.operator('object.loftrig_add_shield', icon='ADD')


@bpy.app.handlers.persistent
def _on_load(*_):
    """0.18: files from older versions: nacelle settings, rig identities and references from joined bodies to their rigs."""
    _last_fp.clear(); _pending.clear(); _claims.clear()
    for ob in bpy.data.objects:
        p = ob.loftrig
        if p.is_rig and not ob.get('loftrig_revolve_props'):
            sp = json.loads(ob.get('loftrig_spec', '{}'))
            if sp.get('kind') == 'REVOLVE':
                live = p.live
                p.live = False
                p.points, p.segments = int(sp['points']), int(sp['segments'])
                p.live = live
                ob['loftrig_revolve_props'] = True
        if ob.get('loftrig_recipe') and not len(p.sources):
            rc = recipe_of(ob)
            if rc:
                link_sources(ob, rc)


CLASSES = (LR_Source, LR_Station, LR_Props, LR_OT_edit_sources, LR_OT_rejoin, LR_OT_car_wheels, LR_OT_sync_stations, LR_OT_select_station, LR_OT_select_spine, LR_OT_back_to_rig, LR_UL_stations, LR_OT_add_template, LR_OT_zone_op, LR_OT_add_wheel, LR_OT_fit_wheels, LR_OT_rebuild, LR_OT_add_station, LR_OT_remove_station, LR_OT_three_view, LR_OT_join,
           LR_OT_pylon_join, LR_OT_canopy_join, LR_OT_blister, LR_OT_check, LR_PT_panel, LR_Package,
           LR_OT_package_apply, LR_OT_split_panels, LR_OT_structure, LR_OT_add_mirrors, LR_PT_package, LR_OT_add_helmet, LR_OT_add_armour_piece, LR_OT_add_armour_set, LR_OT_add_rifle, LR_OT_add_pistol, LR_OT_add_shield, LR_PT_gear, *LG.CLASSES)


def _guard(fn):
    """0.16: every operator reports a readable message instead of a Python traceback."""
    import functools

    @functools.wraps(fn)
    def run(self, context, *a):
        try:
            return fn(self, context, *a)
        except (NotRig, JN.JoinError) as e:
            self.report({'ERROR'}, str(e))
        except Exception as e:
            import traceback
            traceback.print_exc()
            self.report({'ERROR'}, f"{self.bl_label} failed: {type(e).__name__}: {e} (details in the system console)")
        return {'CANCELLED'}
    run._lr_guard = True
    return run


def register():
    for c in CLASSES:
        if issubclass(c, bpy.types.Operator) and not getattr(c.execute, '_lr_guard', False):
            c.execute = _guard(c.execute)
    for c in CLASSES:
        bpy.utils.register_class(c)
    bpy.types.Object.loftrig = PointerProperty(type=LR_Props)
    bpy.types.Object.loftrig_package = PointerProperty(type=LR_Package)
    bpy.app.handlers.depsgraph_update_post.append(_spine_watch)
    bpy.app.handlers.load_post.append(_on_load)
    OV.register()
    if not bpy.app.background and not bpy.app.timers.is_registered(_sync_poll):
        bpy.app.timers.register(_sync_poll, first_interval=0.5, persistent=True)


def unregister():
    if bpy.app.timers.is_registered(_sync_poll):
        bpy.app.timers.unregister(_sync_poll)
    OV.unregister()
    if _on_load in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_on_load)
    if bpy.app.timers.is_registered(_flush):
        bpy.app.timers.unregister(_flush)
    if _spine_watch in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(_spine_watch)
    del bpy.types.Object.loftrig
    del bpy.types.Object.loftrig_package
    for c in reversed(CLASSES):
        bpy.utils.unregister_class(c)
