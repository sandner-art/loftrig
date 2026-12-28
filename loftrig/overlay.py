# SPDX-License-Identifier: GPL-3.0-or-later
"""Viewport station overlay: station rings (orange, the active station yellow and thicker) and the spine (cyan) for every Loftrig rig, toggled per scene."""
import bpy
from mathutils import Vector

_handle = [None]


def overlay_lines(ob, samples=48):
    """World-space line segments (pairs of points) for the stations and spine of a rig - pure data, testable headless."""
    from . import loft as LF
    from . import spec_of
    spec = spec_of(ob)
    if spec.get('kind') != 'LOFT':
        return [], []
    lo = LF.Loft(spec)
    mw = ob.matrix_world
    rings, active = [], []
    act = getattr(getattr(ob, 'loftrig', None), 'active_station', -1)
    for i, s in enumerate(lo.stations):
        r = [mw @ p for p in lo.ring(s['t'])]
        n = len(r)
        dst = active if s.get('idx', i) == act else rings
        for k in range(n if lo.closed else n - 1):
            dst += [r[k], r[(k + 1) % n]]
    overlay_lines.active = active
    sp = [mw @ p for p in lo.spine.pts]
    spine = []
    for a, b in zip(sp, sp[1:]):
        spine += [a, b]
    return rings, spine


def _draw():
    ctx = bpy.context
    if not getattr(ctx.scene, 'loftrig_overlay', False):
        return
    import gpu
    from gpu_extras.batch import batch_for_shader
    sh = gpu.shader.from_builtin('UNIFORM_COLOR')
    gpu.state.line_width_set(2.0)
    gpu.state.depth_test_set('NONE')
    for ob in ctx.visible_objects:
        p = getattr(ob, 'loftrig', None)
        if not p or not p.is_rig:
            continue
        try:
            rings, spine = overlay_lines(ob)
        except Exception:
            continue
        active = getattr(overlay_lines, 'active', [])
        for pts, col, wd in ((rings, (1.0, 0.45, 0.05, 1.0), 2.0), (spine, (0.1, 0.7, 1.0, 1.0), 2.0), (active, (1.0, 0.95, 0.1, 1.0), 4.0)):
            gpu.state.line_width_set(wd)
            if pts:
                b = batch_for_shader(sh, 'LINES', {"pos": [tuple(v) for v in pts]})
                sh.bind()
                sh.uniform_float("color", col)
                b.draw(sh)
    gpu.state.line_width_set(1.0)


def register():
    bpy.types.Scene.loftrig_overlay = bpy.props.BoolProperty(name="Station overlay", default=True,
                                                              description="Draw station rings and spines of Loftrig rigs")
    if _handle[0] is None:
        _handle[0] = bpy.types.SpaceView3D.draw_handler_add(_draw, (), 'WINDOW', 'POST_VIEW')


def unregister():
    if _handle[0] is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_handle[0], 'WINDOW')
        _handle[0] = None
    del bpy.types.Scene.loftrig_overlay
