# SPDX-License-Identifier: GPL-3.0-or-later
"""0.19: whole cars from design lines, as objects in the scene (Add Whole Car, Rebuild from Lines).

A car is an empty with one object per part and one curve object, 'Design Lines': every spline of it is one line of the
body (from the nose to the tail, the +X half), every point of it lies on the finished surface. Drag points in Edit Mode,
then rebuild: windows, arches, lamps and seams are laid onto the changed body again."""
import math
import bpy
from bpy.props import BoolProperty, EnumProperty
from . import linecars as LC

CARS = {'ROUND': (LC.beetle, LC.BEETLE_NET, "Round Saloon", (0.80, 0.42, 0.03)), 'ROADSTER': (LC.corvette, LC.ROADSTER_NET, "Open Roadster", (0.62, 0.012, 0.012))}
KEY, PART, LINES = 'loftrig_linecar', 'loftrig_line_part', 'loftrig_design_lines'
NET, NET_VERSION = 'loftrig_net', 2                        # 2: the stations of 0.20; cars without the key come from 0.19


def materials(paint):
    out = []
    for name, colour, metal, rough in LC.MATERIALS:
        m = bpy.data.materials.new('LR ' + name)
        colour = paint if name == 'Paint' else colour
        if m.node_tree is None:
            m.use_nodes = True
        b = next(n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
        b.inputs['Base Color'].default_value = (*colour, 1)
        b.inputs['Metallic'].default_value = metal
        b.inputs['Roughness'].default_value = rough
        if name == 'Paint':
            b.inputs['Coat Weight'].default_value = 1.0
        if name == 'Clear glass':
            b.inputs['Alpha'].default_value = 0.08
        if name == 'Tinted glass':
            b.inputs['Alpha'].default_value = 0.45
        if name == 'Glow':
            b.inputs['Emission Color'].default_value = (*colour, 1)
            b.inputs['Emission Strength'].default_value = 1.5
        m.diffuse_color = (*colour, {'Clear glass': 0.15, 'Tinted glass': 0.5}.get(name, 1))
        m.metallic, m.roughness = metal, rough
        out.append(m)
    return out


def fill_mesh(me, part):
    """Write a lines.Mesh into a Blender mesh. Material slots and object settings stay."""
    keep = list(me.materials)
    me.clear_geometry()
    me.from_pydata([tuple(map(float, v)) for v in part.V], [], [tuple(map(int, q)) for q in part.F])
    if not me.materials:
        for m in keep:
            me.materials.append(m)
    me.polygons.foreach_set('material_index', [int(m) for m in part.M])
    me.polygons.foreach_set('use_smooth', [True] * len(me.polygons))
    if part.C:
        at = me.attributes.get('crease_edge') or me.attributes.new('crease_edge', 'FLOAT', 'EDGE')
        look = {tuple(sorted(e.vertices)): e.index for e in me.edges}
        for k, s in part.C.items():
            if k in look:
                at.data[look[k]].value = min(1.0, math.sqrt(s / 10.0))     # Blender squares the crease and takes ten times that
    me.update()


def net_to_curve(cu, net):
    for m in range(len(net[0])):
        sp = cu.splines.new('POLY')
        sp.points.add(len(net) - 1)
        for p, row in zip(sp.points, net):
            p.co = (*row[m], 1)


def curve_to_net(cu, base):
    S, M = len(base), len(base[0])
    if len(cu.splines) != M or any(len(sp.points) != S for sp in cu.splines):
        raise ValueError(f"The design lines need {M} lines of {S} points each: move points, do not add or delete them")
    net = [[list(cu.splines[m].points[s].co[:3]) for m in range(M)] for s in range(S)]
    for row in net:                                         # the first and the last line run along the centre plane
        row[0][0] = row[-1][0] = 0.0
        for q in row[1:-1]:
            if q[0] <= 0.0:
                raise ValueError("A design line crosses the centre plane")
    return net


def root_of(ob):
    while ob is not None and KEY not in ob:
        ob = ob.parent
    return ob


def build(context, root, kind, net=None):
    fn, base, _, paint = CARS[kind]
    parts = fn(net) if net is not None else fn()            # may raise: nothing in the scene has changed yet
    have = {c[PART]: c for c in root.children if PART in c}
    mats = None
    for name, part in parts.items():
        ob = have.pop(name, None)
        if ob is None:
            if mats is None:
                first = next((c for c in root.children if PART in c and len(c.data.materials) == len(LC.MATERIALS)), None)
                mats = list(first.data.materials) if first else materials(paint)
            me = bpy.data.meshes.new(name)
            for m in mats:
                me.materials.append(m)
            ob = bpy.data.objects.new(f"{root.name} {name}", me)
            ob[PART] = name
            for c in root.users_collection:
                c.objects.link(ob)
            ob.parent = root
            s = ob.modifiers.new('Subdivision', 'SUBSURF')
            s.levels, s.render_levels = 2, 3 if name in ('Shell', 'Body', 'Front fenders', 'Rear fenders') else 2
        fill_mesh(ob.data, part)
    return parts


class LR_OT_add_line_car(bpy.types.Operator):
    bl_idname = 'object.loftrig_add_line_car'
    bl_label = "Add Whole Car"
    bl_description = "A complete car whose body follows design lines you can drag: separate fenders or open cockpit, windows, lamps, wheels"
    bl_options = {'REGISTER', 'UNDO'}
    kind: EnumProperty(name="Car", items=[('ROUND', "Round saloon", "Separate round fenders, running boards, chrome bumpers"),
                                          ('ROADSTER', "Open roadster", "Sculpted fenders, open cockpit, raked windscreen, vents")])
    lines: BoolProperty(name="Design lines", default=True, description="Add the editable lines the body is built from")

    def execute(self, context):
        fn, base, title, _ = CARS[self.kind]
        root = bpy.data.objects.new(title, None)
        root.empty_display_type, root.empty_display_size = 'PLAIN_AXES', 0.5
        root[KEY] = self.kind
        root[NET] = NET_VERSION
        context.collection.objects.link(root)
        root.location = context.scene.cursor.location
        parts = build(context, root, self.kind)
        if self.lines:
            cu = bpy.data.curves.new(title + " Design Lines", 'CURVE')
            cu.dimensions = '3D'
            net_to_curve(cu, base)
            ob = bpy.data.objects.new(title + " Design Lines", cu)
            ob[LINES] = True
            ob.show_in_front = True
            for c in root.users_collection:
                c.objects.link(ob)
            ob.parent = root
        for o in list(context.selected_objects):
            o.select_set(False)
        root.select_set(True)
        context.view_layer.objects.active = root
        self.report({'INFO'}, f"{title}: {sum(len(p.F) for p in parts.values())} quads. Drag points of the design lines, then Rebuild from Lines")
        return {'FINISHED'}


class LR_OT_rebuild_lines(bpy.types.Operator):
    bl_idname = 'object.loftrig_rebuild_lines'
    bl_label = "Rebuild from Lines"
    bl_description = "Build the car body again from its design lines. Materials, modifiers and transforms stay"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return root_of(context.active_object) is not None

    def execute(self, context):
        ob = context.active_object
        if ob.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        root = root_of(ob)
        kind = root[KEY]
        cu = next((c for c in root.children if LINES in c), None)
        if cu is None:
            raise ValueError("This car has no design lines object")
        if root.get(NET, 1) != NET_VERSION:
            raise ValueError("This car was made with Loftrig 0.19, whose design lines have other stations. It stays as it is; add the car again to edit the new one")
        build(context, root, kind, curve_to_net(cu.data, CARS[kind][1]))
        return {'FINISHED'}


CLASSES = (LR_OT_add_line_car, LR_OT_rebuild_lines)
