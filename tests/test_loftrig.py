"""Loftrig regression tests. Run with Blender's Python module:  python tests/test_loftrig.py
(pip install bpy), or  blender -b --python tests/test_loftrig.py. The addon folder 'loftrig' sits next to 'tests'."""
import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import bpy
import loftrig as L
from mathutils import Matrix, Vector

L.register()
C, D, OP = bpy.context, bpy.data, bpy.ops.object


def update():
    C.view_layer.update()


def activate(o, *more):
    if C.object and C.object.mode != 'OBJECT':
        OP.mode_set(mode='OBJECT')
    for x in list(C.selected_objects):
        x.select_set(False)
    for m in (o, *more):
        m.hide_set(False); m.select_set(True)
    C.view_layer.objects.active = o
    update()


def template(name, **kw):
    OP.loftrig_add_template(template=name, **kw)
    update()
    return C.active_object


def co(o, world=False):
    m = o.matrix_world if world else Matrix()
    return [m @ v.co for v in o.data.vertices]


def far(a, b):
    return max((p - q).length for p, q in zip(a, b)) if len(a) == len(b) else math.inf


def top(o):
    return max(p.z for p in co(o))


def stations(o):
    return [(s.t, s.sx, s.sy, s.ox, s.oy) for s in o.loftrig.stations]


def join(host, *parts, **kw):
    activate(host, *parts)
    assert OP.loftrig_join(**kw) == {'FINISHED'}
    update()
    return C.active_object


class Base(unittest.TestCase):
    def setUp(self):
        if C.object and C.object.mode != 'OBJECT':
            OP.mode_set(mode='OBJECT')
        for coll in (D.objects, D.meshes, D.curves, D.materials):
            for x in list(coll):
                coll.remove(x)
        for c in list(D.collections):
            D.collections.remove(c)
        C.scene.cursor.location = (0, 0, 0)

    def close(self, a, b, tol=1e-4):
        self.assertLess(abs(a - b), tol, f'{a} != {b}')


class StationEdits(Base):
    def test_hard_point_keeps_station_edit(self):
        o = template('CAR_SALOON'); s = o.loftrig.stations[8]
        s.sx *= 1.15; w = s.sx
        o.loftrig_package.belt += 0.01
        self.close(o.loftrig.stations[8].sx, w, 0.02)
        for _ in range(4):                                  # and it does not drift or build up
            o.loftrig_package.belt += 0.01; o.loftrig_package.belt -= 0.01
        self.close(o.loftrig.stations[8].sx, w, 0.02)

    def test_unedited_car_matches_pure_package(self):
        a = template('CAR_SALOON'); a.loftrig_package.roof_h = 1.55; pa = co(a)
        OP.loftrig_package_apply(keep_edits=False)
        self.assertLess(far(pa, co(a)), 1e-5)

    def test_discard_edits(self):
        o = template('CAR_SALOON'); w = o.loftrig.stations[8].sx
        o.loftrig.stations[8].sx *= 1.15
        OP.loftrig_package_apply(keep_edits=False)
        self.close(o.loftrig.stations[8].sx, w)

    def test_added_removed_and_moved_stations_survive(self):
        o = template('CAR_SALOON'); p = o.loftrig; n = len(p.stations)
        OP.loftrig_add_station(t=0.5)
        k = next(i for i, s in enumerate(p.stations) if abs(s.t - 0.5) < 1e-5)
        p.stations[k].sy *= 1.05
        OP.loftrig_remove_station(index=3)
        gone = 4
        p.stations[5].t += 0.004; moved = p.stations[5].t
        o.loftrig_package.belt += 0.01
        self.assertEqual(len(p.stations), n)
        self.assertTrue(any(s.sid == -1 and abs(s.t - 0.5) < 1e-5 for s in p.stations))
        self.assertFalse(any(s.sid == gone for s in p.stations))
        self.assertTrue(any(abs(s.t - moved) < 2e-3 for s in p.stations))

    def test_spine_edit_survives(self):
        o = template('CAR_SALOON'); pts = o.loftrig.spine.data.splines[0].points
        k = len(pts) // 2; z0 = pts[k].co.z
        o.loftrig.live = False
        pts[k].co.z += 0.05
        o.loftrig.live = True
        o.loftrig_package.belt += 0.001
        self.close(o.loftrig.spine.data.splines[0].points[k].co.z, z0 + 0.05, 0.01)

    def test_file_from_before_018(self):
        o = template('CAR_SALOON')
        for s in o.loftrig.stations:
            s.sid = 0
        o.loftrig.stations[8].sx *= 1.15; w = o.loftrig.stations[8].sx
        o.loftrig_package.belt += 0.01
        self.close(o.loftrig.stations[8].sx, w, 0.02)


class Duplicates(Base):
    def test_copy_has_own_spine_and_stays_put(self):
        o = template('FUSELAGE'); activate(o); OP.duplicate(); d = C.active_object
        d.location.x += 5; update()
        self.assertNotEqual(d.loftrig.spine, o.loftrig.spine)
        L.rebuild(d); update()
        self.close(sum(p.x for p in co(d, True)) / len(d.data.vertices), 5.0)

    def test_editing_a_copied_car_leaves_the_original(self):
        o = template('CAR_SALOON'); before = co(o); activate(o); OP.duplicate(); d = C.active_object; update()
        d.loftrig_package.roof_h = 1.6; update(); L.rebuild(o)
        self.assertLess(far(before, co(o)), 1e-6)
        self.assertGreater(top(d), top(o) + 0.05)

    def test_editing_the_original_leaves_the_copy(self):
        o = template('CAR_SALOON'); activate(o); OP.duplicate(); d = C.active_object; update(); before = co(d)
        o.loftrig_package.roof_h = 1.6; update(); L.rebuild(d)
        self.assertLess(far(before, co(d)), 1e-6)

    def test_linked_copy(self):
        o = template('FUSELAGE'); activate(o); OP.duplicate(linked=True); d = C.active_object; update()
        self.assertNotEqual(o.data, d.data)
        d.loftrig.stations[3].sx *= 2; self.assertNotEqual(max(p.x for p in co(o)), max(p.x for p in co(d)))

    def test_spine_shared_on_purpose_stays_shared(self):
        a, b = template('FUSELAGE'), template('DUCT')
        b.loftrig.spine = a.loftrig.spine; update(); L.rebuild(b)
        self.assertEqual(a.loftrig.spine, b.loftrig.spine)


class Stations(Base):
    def test_crossed_stations_sync_to_themselves(self):
        o = template('FUSELAGE'); o.loftrig.stations[4].t = 0.9; before = stations(o)
        OP.loftrig_sync_stations()
        self.assertEqual(before, stations(o))
        ring = L._station_rings(o)[4]; y = sum(o.data.vertices[i].co.y for i in ring) / len(ring)
        self.assertGreater(y, 3.5)                             # t = 0.9 of a 10 m hull: the loop of station 4 itself

    def test_shape_stays_with_its_station(self):
        o = template('FUSELAGE'); p = o.loftrig; p.stations[4].shape = json.dumps([0.2] * p.points)
        OP.loftrig_add_station(t=0.1)
        shaped = [round(s.t, 2) for s in p.stations if s.shape and max(json.loads(s.shape)) > 0.01]
        self.assertEqual(shaped, [0.62])
        self.assertEqual([s.t for s in p.stations], sorted(s.t for s in p.stations))

    def test_add_station_barely_changes_shape(self):
        o = template('FUSELAGE'); a = L.LF.Loft(L.spec_of(o)); ts = [k / 40 for k in range(41)]; r0 = [a.ring(t) for t in ts]
        OP.loftrig_add_station(t=0.135); b = L.LF.Loft(L.spec_of(o))
        self.assertLess(max(far(r, b.ring(t)) for r, t in zip(r0, ts)), 0.01)

    def test_remove_station(self):
        o = template('WING'); n = len(o.loftrig.stations)
        self.assertEqual(OP.loftrig_remove_station(index=1), {'FINISHED'})
        self.assertEqual(len(o.loftrig.stations), n - 1)
        self.assertEqual(OP.loftrig_remove_station(index=0), {'CANCELLED'})       # two stations are the minimum

    def test_unedited_sync_changes_nothing(self):
        for t in ('CAR_SALOON', 'CAR_SPORTS', 'CAR_SUV', 'FUSELAGE', 'WING', 'DUCT', 'TYRE'):
            with self.subTest(t):
                o = template(t); before = stations(o)
                OP.loftrig_sync_stations(); OP.loftrig_sync_stations(shape=True)
                self.assertEqual(before, stations(o)); self.assertFalse(any(s.shape for s in o.loftrig.stations))

    def test_sync_reads_an_edited_loop(self):
        for t, k in (('FUSELAGE', 3), ('CAR_SALOON', 8), ('CAR_SUV', 8)):
            with self.subTest(t):
                o = template(t); before = stations(o)
                for i in L._station_rings(o)[k]:
                    o.data.vertices[i].co.x *= 1.1
                OP.loftrig_sync_stations(); after = stations(o)
                self.close(after[k][1], before[k][1] * 1.1, 1e-3)
                self.assertEqual([s for i, s in enumerate(before) if i != k], [s for i, s in enumerate(after) if i != k])

    def test_shape_sync_round_trip(self):
        o = template('FUSELAGE'); ring = L._station_rings(o)[3]
        c = sum((o.data.vertices[i].co for i in ring), Vector()) / len(ring)
        for i in ring:
            v = o.data.vertices[i]; f = 1.0 + 0.1 * abs(v.co.x)
            v.co.x *= f; v.co.z = c.z + (v.co.z - c.z) * f
        want = [o.data.vertices[i].co.copy() for i in ring]
        OP.loftrig_sync_stations(shape=True)
        self.assertLess(far(want, [o.data.vertices[i].co for i in L._station_rings(o)[3]]), 2e-3)


class Joins(Base):
    def tip(self, o):
        p = co(o, True); m = max(v.x for v in p); s = [v for v in p if v.x > m - 0.02]
        return [max(v[k] for v in s) - min(v[k] for v in s) for k in (1, 2)]

    def check_tip(self, **tf):
        f, w = template('FUSELAGE'), template('WING')
        for k, v in tf.items():
            setattr(w, k, v)
        update(); want = self.tip(w); j = join(f, w, mirror=False); got = self.tip(j)
        for a, b in zip(want, got):
            self.close(a, b, 1e-3)

    def test_plain(self): self.check_tip()
    def test_scaled(self): self.check_tip(scale=(0.5, 0.5, 0.5))
    def test_uneven_scale(self): self.check_tip(scale=(0.8, 0.6, 1.2))
    def test_rolled(self): self.check_tip(rotation_euler=(0, math.radians(-20), 0))
    def test_pitched(self): self.check_tip(rotation_euler=(math.radians(15), 0, 0))

    def test_moved_pair_gives_the_same_body_moved(self):
        f, w = template('FUSELAGE'), template('WING'); j = join(f, w, mirror=False); a = co(j, True)
        m = Matrix.Translation((3, 1, 2)) @ Matrix.Rotation(0.5, 4, 'Z') @ Matrix.Rotation(0.3, 4, 'X')
        for o in (f, w):
            o.matrix_world = m @ o.matrix_world
        update(); activate(j); OP.loftrig_rejoin()
        self.assertLess(far([m @ v for v in a], co(j, True)), 1e-3)

    def test_scaled_canopy_host(self):
        f = template('FUSELAGE'); activate(f); OP.loftrig_canopy_join(); a = co(C.active_object, True)
        self.setUp()
        f = template('FUSELAGE'); f.scale = (2, 2, 2); f.rotation_euler = (0, 0, 0.7); update(); m = f.matrix_world.copy()
        activate(f); OP.loftrig_canopy_join(); b = co(C.active_object, True)
        self.assertLess(far([m @ v for v in a], b), 1e-3)

    def test_rename_everything_then_rejoin(self):
        f, w = template('FUSELAGE'), template('WING'); j = join(f, w); a = co(j)
        f.name, w.name, j.name = 'Body', 'Fuselage', 'Plane'                # also reuse the old host name for the wing
        activate(j)
        self.assertEqual(OP.loftrig_rejoin(), {'FINISHED'})
        self.assertLess(far(a, co(j)), 1e-6)
        self.assertEqual(OP.loftrig_edit_sources(), {'FINISHED'}); self.assertEqual(C.active_object, f)
        self.assertEqual(OP.loftrig_rejoin(), {'FINISHED'}); self.assertEqual(C.active_object, j)

    def test_deleted_source_can_be_brought_back(self):
        f, w = template('FUSELAGE'), template('WING'); j = join(f, w)
        for c in list(w.users_collection):
            c.objects.unlink(w)
        activate(j); self.assertEqual(OP.loftrig_edit_sources(), {'FINISHED'})
        self.assertTrue(w.visible_get())

    def test_engine_and_wing_rename(self):
        f, w = template('FUSELAGE'), template('WING'); j = join(f, w)
        self.assertEqual(OP.loftrig_pylon_join(), {'FINISHED'}); a = co(j); w.name = 'Main wing'
        self.assertEqual(OP.loftrig_rejoin(), {'FINISHED'}); self.assertLess(far(a, co(j)), 1e-6)

    def test_nacelle_join_says_why(self):
        f, n = template('FUSELAGE'), template('NACELLE'); activate(f, n)
        with self.assertRaisesRegex(RuntimeError, 'revolved body'):
            OP.loftrig_join()


class KeepsUserWork(Base):
    def dress(self, o):
        me = o.data; m = D.materials.new('Paint')
        for k in range(len(me.materials)):
            me.materials[k] = m
        if not len(me.materials):
            me.materials.append(m)
        uv = me.uv_layers.new(name='UV')
        for l in me.loops:
            v = me.vertices[l.vertex_index].co; uv.uv[l.index].vector = (v.y, v.z)
        g = o.vertex_groups.new(name='Front'); g.add([v.index for v in me.vertices if v.co.y < 0], 1.0, 'REPLACE')
        return m

    def check(self, o, m, uv_tol):
        me = o.data
        self.assertTrue(all(x == m for x in me.materials))
        self.assertEqual([u.name for u in me.uv_layers], ['UV'])
        err = sorted((me.uv_layers['UV'].uv[l.index].vector - Vector((me.vertices[l.vertex_index].co.y, me.vertices[l.vertex_index].co.z))).length for l in me.loops)
        self.assertLess(err[len(err) // 2], uv_tol)
        w = [v for v in me.vertices if any(g.weight > 0.5 for g in v.groups)]
        self.assertGreater(len(w), len(me.vertices) * 0.3)
        self.assertLess(max(v.co.y for v in w), 0.6)

    def test_same_topology(self):
        for t in ('CAR_SALOON', 'FUSELAGE'):
            with self.subTest(t):
                self.setUp(); o = template(t); m = self.dress(o); n = len(o.data.polygons)
                o.loftrig.stations[2].sy *= 1.02
                self.assertEqual(n, len(o.data.polygons)); self.check(o, m, 0.03)

    def test_changed_topology(self):
        o = template('CAR_SALOON'); m = self.dress(o); n = len(o.data.polygons)
        o.loftrig_package.belt += 0.02                     # adds shut lines, glass and lamps on the first change
        self.assertNotEqual(n, len(o.data.polygons)); self.check(o, m, 0.03)
        self.setUp(); o = template('FUSELAGE'); m = self.dress(o); o.loftrig.points = 40; self.check(o, m, 0.03)

    def test_painted_faces_and_smooth_shading(self):
        o = template('FUSELAGE'); a, b = D.materials.new('A'), D.materials.new('B'); o.data.materials.append(a); o.data.materials.append(b)
        for p in o.data.polygons:
            p.material_index = int(p.center.y > 0); p.use_smooth = True
        for change in (lambda: setattr(o.loftrig.stations[3], 'sx', 1.7), lambda: setattr(o.loftrig, 'points', 40)):
            change()
            bad = [p for p in o.data.polygons if p.material_index != int(p.center.y > 0) and abs(p.center.y) > 0.3]
            self.assertFalse(bad); self.assertTrue(all(p.use_smooth for p in o.data.polygons))

    def test_colour_scheme_switch_remembers_materials(self):
        o = template('CAR_SALOON'); o.loftrig_package.belt += 0.01; m = D.materials.new('Paint'); o.data.materials[2] = m
        o.loftrig_package.colour = 'ZONE'
        self.assertTrue(o.data.materials[1].name.startswith('LR_zone_')); self.assertEqual(max(p.material_index for p in o.data.polygons) < 10, True)
        o.loftrig_package.colour = 'PANEL'
        self.assertEqual(o.data.materials[2], m)

    def test_joined_body_and_wheels(self):
        j = join(template('FUSELAGE'), template('WING')); m = self.dress(j); OP.loftrig_rejoin(); self.assertEqual(j.data.materials[0], m); self.assertTrue(j.data.uv_layers)
        self.setUp(); o = template('CAR_SALOON'); w = next(c for c in o.children if 'wheel' in c.name); w.data.materials.append(D.materials.new('Rubber')); nm = w.name; n = len(o.children)
        o.name = 'MyCar'; o.loftrig_package.track_f += 0.02
        self.assertEqual(D.objects[nm].data.materials[0].name, 'Rubber')
        self.assertEqual(sum('wheel' in c.name for c in o.children), sum('wheel' in c.name for c in o.children if c.get('loftrig_wheel_key')))


class Repeatable(Base):
    def test_rebuild_gives_the_same_numbering(self):
        """User layers stay exact only when equal topology means equal vertex numbering."""
        for t in ('CAR_SALOON', 'CAR_SPORTS', 'CAR_SUV'):
            for face in ('CARVED', 'INSERTS'):
                with self.subTest(t=t, face=face):
                    self.setUp(); o = template(t); pk = o.loftrig_package; pk.face_style_front = pk.face_style_rear = face
                    a, b = L.build_from_spec(L.spec_of(o)), L.build_from_spec(L.spec_of(o))
                    f = lambda bm: ([tuple(v.co) for v in bm.verts], [[v.index for v in f.verts] for f in bm.faces])
                    a.verts.index_update(); b.verts.index_update()
                    self.assertTrue(f(a) == f(b))

    def test_uv_is_exact_over_many_slider_steps(self):
        o = template('CAR_SALOON'); o.loftrig_package.belt += 0.001
        uv = o.data.uv_layers.new(name='UV'); want = [(i * 0.37 % 1, i * 0.11 % 1) for i in range(len(o.data.loops))]
        for i, w in enumerate(want):
            uv.uv[i].vector = w
        n = len(o.data.polygons)
        for _ in range(6):
            o.loftrig.stations[8].sx *= 1.0005
        self.assertEqual(n, len(o.data.polygons))
        self.assertLess(max(abs(o.data.uv_layers['UV'].uv[i].vector[0] - w[0]) for i, w in enumerate(want)), 1e-5)


class Smaller(Base):
    def test_nacelle_sliders(self):
        o = template('NACELLE'); a = len(o.data.polygons)
        o.loftrig.points = 40; b = len(o.data.polygons); o.loftrig.segments = 48
        self.assertEqual((a, b, len(o.data.polygons)), (28 * 32, 40 * 32, 40 * 48))
        for op in (OP.loftrig_add_station, OP.loftrig_remove_station, OP.loftrig_sync_stations):
            with self.assertRaisesRegex(RuntimeError, 'no stations'):
                op()

    def test_parts_update_in_place(self):
        o = template('CAR_SALOON')
        for op in ('structure_guide', 'add_mirrors', 'split_panels', 'fit_wheels'):
            with self.subTest(op):
                activate(o); getattr(OP, 'loftrig_' + op)(); n = len(D.objects)
                activate(o); getattr(OP, 'loftrig_' + op)(); self.assertEqual(n, len(D.objects))

    def test_gear_at_cursor(self):
        C.scene.cursor.location = (3, 1, 2)
        for op in ('helmet', 'armour_piece', 'armour_set', 'rifle', 'pistol', 'shield'):
            getattr(OP, 'loftrig_add_' + op)(); self.assertEqual(tuple(C.active_object.location), (3, 1, 2), op)

    def test_save_load_and_old_file(self):
        f, w = template('FUSELAGE'), template('WING'); j = join(f, w); n = template('NACELLE'); jn, nn = j.name, n.name
        j.loftrig.sources.clear(); del n['loftrig_revolve_props']; n.loftrig.live = False; n.loftrig.points = 32; n.loftrig.segments = 4   # as 0.17 saved it
        path = os.path.join(tempfile.mkdtemp(), 'a.blend'); bpy.ops.wm.save_as_mainfile(filepath=path); bpy.ops.wm.open_mainfile(filepath=path)
        n, j = D.objects[nn], D.objects[jn]
        self.assertEqual((n.loftrig.points, n.loftrig.segments, len(j.loftrig.sources)), (28, 32, 2))
        D.objects['Fuselage'].name = 'Body'; activate(j); self.assertEqual(OP.loftrig_rejoin(), {'FINISHED'})

    def test_panels_draw(self):
        """Draws every panel against a stand-in layout: all operators and properties it names must exist."""
        class Op:
            pass

        class Lay:
            def prop(s, data, name, **k): assert name in data.bl_rna.properties, name
            def operator(s, idn, **k): assert hasattr(OP, idn.split('.')[1]) and idn.split('.')[1] in dir(OP), idn; return Op()
            def operator_menu_enum(s, idn, prop, **k): s.operator(idn); return Op()
            def template_list(s, *a, **k): pass
            def label(s, **k): pass
            def row(s, **k): return Lay()
            column = box = row

        class Me:
            layout = Lay()
        objs = [None, template('CAR_SALOON'), template('NACELLE'), template('FUSELAGE')]; objs.append(objs[-1].loftrig.spine)
        objs.append(join(objs[3], template('WING')))
        for o in objs:
            C.view_layer.objects.active = o
            for P in (L.LR_PT_panel, L.LR_PT_package, L.LR_PT_gear):
                if not hasattr(P, 'poll') or P.poll(C):
                    P.draw(Me, C)

    def test_list_order(self):
        o = template('FUSELAGE'); o.loftrig.stations[4].t = 0.9
        self.assertEqual(L.LR_UL_stations.filter_items(None, C, o.loftrig, 'stations')[1], [0, 1, 2, 3, 5, 4, 6])

    def test_templates_are_clean(self):
        for t in ('FUSELAGE', 'WING', 'NACELLE', 'DUCT', 'CAR_SALOON', 'CAR_SPORTS', 'CAR_SUV', 'TYRE'):
            with self.subTest(t):
                self.assertEqual(template(t).loftrig.status, 'GREEN')

    def test_register_twice(self):
        L.unregister(); L.register()


class WheelArches(unittest.TestCase):
    """Arches cut into five free-form car bodies (tests/arch_bodies) must not add crossing faces."""

    @staticmethod
    def crossings(bm):
        from mathutils.bvhtree import BVHTree
        bm.faces.ensure_lookup_table()
        tree = BVHTree.FromBMesh(bm)
        return sum(1 for i, j in tree.overlap(tree)
                   if i < j and not set(bm.faces[i].verts) & set(bm.faces[j].verts))

    def check(self, name, **sizes):
        import bmesh
        import numpy as np
        d = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'arch_bodies', name + '.npz'))
        for depth in (.22, .17, .13):
            for scale, lift in ((1, 0), (1.12, .05), (.8, -.04)):
                with self.subTest(body=name, depth=depth, scale=scale, lift=lift):
                    bm = bmesh.new()
                    grid = [[bm.verts.new(p) for p in row] for row in d['grid'].tolist()]
                    for a, b in zip(grid, grid[1:]):
                        for i in range(len(a)):
                            k = (i + 1) % len(a)
                            bm.faces.new((a[i], a[k], b[k], b[i]))
                    bm.normal_update()
                    if sum(f.normal.dot(f.calc_center_median()) for f in bm.faces) < 0:
                        bmesh.ops.reverse_faces(bm, faces=bm.faces)
                    self.assertEqual(self.crossings(bm), 0)
                    surface = L.JN.surface_cache(bm, grid)
                    try:
                        for x, y, z in d['centres'].tolist():
                            L.JN.wheel_arch(bm, grid, (x, y, z + lift), float(d['radius']) * scale, depth=depth,
                                            flare=.012, surface=surface)
                    except L.JN.JoinError:
                        self.assertNotEqual((scale, lift), (1, 0))        # only the odd sizes may be refused
                        bm.free()
                        continue
                    self.assertEqual(self.crossings(bm), 0)
                    L.QC.angle_relax(bm)
                    self.assertEqual(self.crossings(bm), 0)
                    st = L.QC.mesh_stats(bm)
                    self.assertEqual((st['concave_corners'], st['quad_pct'], st['nonmanifold_edges']), (0, 100.0, 0))
                    bm.free()

    def test_folded(self):
        self.check('folded')

    def test_geometric(self):
        self.check('geometric')

    def test_muscle(self):
        self.check('muscle')

    def test_streamline(self):
        self.check('streamline')

    def test_utility(self):
        self.check('utility')


class LineCars(unittest.TestCase):
    """0.19: whole cars from design lines."""

    def _add(self, kind):
        OP.loftrig_add_line_car(kind=kind)
        root = C.active_object
        parts = {c['loftrig_line_part']: c for c in root.children if 'loftrig_line_part' in c}
        lines = next(c for c in root.children if 'loftrig_design_lines' in c)
        return root, parts, lines

    def test_closed_quads_and_no_crossing_on_the_surface(self):
        from mathutils.bvhtree import BVHTree
        from loftrig import linecars as LC
        for make, body in ((LC.beetle, 'Shell'), (LC.corvette, 'Body')):
            parts = make()
            for name, m in parts.items():
                edges = {}
                for q in m.F:
                    self.assertEqual(len(set(q)), 4, name)
                    for a, b in zip(q, q[1:] + q[:1]):
                        edges.setdefault((min(a, b), max(a, b)), []).append(a < b)
                self.assertTrue(all(sorted(e) == [False, True] for e in edges.values()), name)
            V, F = parts[body].dense(1)
            F = [tuple(int(i) for i in q) for q in F]
            tree = BVHTree.FromPolygons([tuple(v) for v in V], F)
            self.assertEqual([1 for a, b in tree.overlap(tree) if a < b and not set(F[a]) & set(F[b])], [], body)

    def test_rebuild_follows_the_lines_and_keeps_materials(self):
        root, parts, lines = self._add('ROADSTER')
        body = parts['Body']
        paint = body.data.materials[0]
        top = max(v.co.z for v in body.data.vertices)
        for sp in lines.data.splines:
            for p in sp.points:
                p.co.z += .05 * max(0.0, p.co.z - .5) / .5
        activate(root)
        OP.loftrig_rebuild_lines()
        self.assertGreater(max(v.co.z for v in body.data.vertices), top + .03)
        self.assertIs(body.data.materials[0], paint)
        self.assertEqual(len([m for m in body.modifiers if m.type == 'SUBSURF']), 1)

    def test_bad_lines_change_nothing(self):
        root, parts, lines = self._add('ROUND')
        n = len(parts['Shell'].data.vertices)
        lines.data.splines[3].points[4].co.x = -.2
        activate(root)
        with self.assertRaises(RuntimeError):
            OP.loftrig_rebuild_lines()
        self.assertEqual(len(parts['Shell'].data.vertices), n)

    def test_every_part_is_there_and_backs_are_symmetric(self):
        from loftrig import linecars as LC
        for make, names in ((LC.beetle, ('Tail lamps', 'Louvres', 'Rear bumper', 'Exhausts', 'Seats')), (LC.corvette, ('Spoiler', 'Tail lamps', 'Plate', 'Exhausts'))):
            parts = make()
            for name in names:
                V, F = parts[name].arrays()
                self.assertGreater(len(F), 0)
                if name not in ('Seats', 'Exhausts'):
                    self.assertAlmostEqual(float(V[:, 0].max()), -float(V[:, 0].min()), 3, name)
            for name, m in parts.items():
                self.assertLess(max(m.M), len(LC.MATERIALS), name)

    def test_parts_follow_the_lines(self):
        import numpy as np
        from loftrig import linecars as LC
        for make, net, body in ((LC.beetle, LC.BEETLE_NET, 'Shell'), (LC.corvette, LC.ROADSTER_NET, 'Body')):
            old = make()
            same = make([list(r) for r in net])
            for k in old:
                self.assertEqual(float(np.abs(np.array(old[k].V) - np.array(same[k].V)).max()), 0.0, k)
            new = make([[(x * 1.05, y * 1.12, z) for x, y, z in r] for r in net])
            self.assertEqual(set(old), set(new))
            for k in old:
                a, b = np.array(old[k].V), np.array(new[k].V)
                far = np.abs(a[:, 1]).max()
                self.assertGreater(np.abs(b[:, 1]).max(), far + .04 * far, k)          # everything went along
                self.assertAlmostEqual(float(b[:, 0].max()), -float(b[:, 0].min()), 2, k) if k != 'Dashboard' else None
            w0, w1 = np.array(old['Wheels'].V), np.array(new['Wheels'].V)
            self.assertAlmostEqual(float(np.ptp(w0[:, 2])), float(np.ptp(w1[:, 2])), 6)
            self.assertAlmostEqual(float(w0[:, 2].min()), float(w1[:, 2].min()), 6)

    def test_round_lamps_stay_round(self):
        import numpy as np
        from loftrig import linecars as LC
        a, b = LC.beetle(), LC.beetle([[(x, y * 1.2, z) for x, y, z in r] for r in LC.BEETLE_NET])
        P, Q = (np.array([v for v in p['Headlamps'].V if v[0] > 0]) for p in (a, b))
        dist = lambda M: np.linalg.norm(M[:40, None] - M[None, -40:], axis=2)
        r = dist(Q) / dist(P)
        self.assertLess(float(r.max() - r.min()), 1e-6)

    def test_cars_from_019_are_left_alone(self):
        root, parts, lines = self._add('ROADSTER')
        del root['loftrig_net']
        n, kids = len(parts['Body'].data.vertices), len(root.children)
        activate(root)
        with self.assertRaises(RuntimeError):
            OP.loftrig_rebuild_lines()
        self.assertEqual((len(parts['Body'].data.vertices), len(root.children)), (n, kids))


class RoundFlare(unittest.TestCase):
    def test_new_cars_swell_and_old_specs_keep_the_ramp(self):
        o = template('CAR_SALOON')
        spec = json.loads(o['loftrig_spec'])
        self.assertTrue(all(a['reach'] > 0 for a in spec['arches']))
        new = L.build_from_spec(json.loads(o['loftrig_spec']))
        for a in spec['arches']:
            a.pop('reach')
        old = L.build_from_spec(spec)
        self.assertEqual(len(new.verts), len(old.verts))
        for bm in (new, old):
            self.assertEqual(L.QC.self_intersections(bm), 0)


if __name__ == '__main__':
    argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else ([] if bpy.app.binary_path and bpy.app.background and 'blender' in os.path.basename(bpy.app.binary_path).lower() else sys.argv[1:])
    unittest.main(argv=['loftrig'] + argv)
