# Loftrig

A Blender add-on for car bodies and other lofted forms. Shapes are built from editable stations, hard points and design lines, and come out as quad meshes.

- **Form templates:** cars, fuselage, wing, nacelle, duct, tyre and submarine. Every station stays editable.
- **Car package:** set the hard points of a car and regenerate the body from them, with panels, glass, wheels, mirrors and a structure guide.
- **Whole cars:** a round saloon and an open roadster. Drag their design lines, then press "Rebuild from Lines".
- **Joins:** join wings, pylons, nacelles and canopies to a body with quads.
- **Quality check:** quads, poles, open edges and self-intersections, rated green, amber or red.
- **Sci-fi gear:** helmets, armour, weapons and a shield.

What changed in each version is in [loftrig/CHANGELOG.md](loftrig/CHANGELOG.md).

## Install

Needs Blender 5.2 or newer.

1. Build the add-on zip from this folder:

       mkdir -p dist
       blender --command extension build --source-dir loftrig --output-dir dist

2. In Blender, open Edit > Preferences > Get Extensions, choose "Install from Disk" in the menu at the top right, and pick the zip in `dist`.

The panel is in the sidebar of the 3D view (press N), on the Loftrig tab.

## Test

With Blender:

    blender -b --python tests/test_loftrig.py

Or without it, using Python 3.13:

    python3.13 -m venv env
    env/bin/pip install "bpy==5.2.*"
    env/bin/python tests/test_loftrig.py

## License

GPL-3.0-or-later, see [LICENSE](LICENSE). Copyright 2026 Dan Sandner.
