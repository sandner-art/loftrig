# Loftrig 0.21.0

**Every part of a whole car follows the design lines**
- "Rebuild from Lines" now takes everything along: fenders, bumpers, running boards, glass, grille, spoiler, seats and dashboard bend with the body. Lamps, mirrors and the saloon's exhausts move, turn and scale as one piece, so round lamps stay round.
- Windows, vents, lamp recesses and seams move with the lines too. Before, they stayed where they were in space.
- Wheels and their arches move along and across with the body, keep their size and stay on the ground.
- Cars saved with 0.20 can be rebuilt. Nothing changes until you press the button.

**Open roadster**
- The rear deck and the shoulder above the door are smoothed by up to 2.4 cm, so reflections run more evenly over them. The fairings behind the seats are separate parts now.

# Loftrig 0.20.0

**The two whole cars have real backs**
- Both were rebuilt behind the doors from a rear photo each. In 0.19 the backs were estimates.
- Round saloon: lower, shorter tail, large rear window, long quarter window, engine lid with louvres and lock, upright tail lamps, rear apron, bumper with overriders, two exhausts. The windows are tinted glass now, with seats, a rear bench, a dashboard and a steering wheel behind them.
- Open roadster: flat tail with a wedge spoiler and brake light, recessed tail lamps, a folded edge over a black lower panel, number plate recess, four exhausts, fuel door and side vents. The deck is lower in the middle with two fairings behind the seats. The fold along the door is sharper and runs straight.
- The front and rear photos of the round saloon disagree by about 30 cm on where the door ends. The rear photo decides from the door's rear edge backwards, the front photo decides the rest.
- The design lines of both cars have moved stations. Whole cars saved with 0.19 open unchanged, but "Rebuild from Lines" refuses them and says why: add the car again to edit the new shape.
- New materials: Tinted glass and Glow.

# Loftrig 0.19.0

**Whole cars from design lines (new)**
- "Add Whole Car" makes a round saloon with separate fenders, or an open roadster with sculpted fenders and a cockpit. Both were traced from one photo each; the sides the photo does not show are estimates.
- The body follows a net of design lines. Every point of a line lies on the finished surface. Drag points of the "Design Lines" object, then press "Rebuild from Lines": windows, arches, lamps and seams are laid onto the new shape. Materials, modifiers and transforms stay. Move points only, do not add or delete them.
- Windows, vents, lamps and the grille are cut to smooth outlines instead of following the cells.
- The spline stations of the older car templates are unchanged; the two new cars do not use the Package panel.

**Wheel arches of the car templates**
- The flare now swells the body side smoothly over 28 cm round the wheel. Before, it ended on the cut-out block and left dents at 45 degrees. Deep dents round the wheels drop from 12-16 % of that area to 4-8 %.
- Cars in existing files keep their old arches until you regenerate them from the package.

# Loftrig 0.18.1

- Wheel arches no longer leave faces that cut through each other. The return flange now runs straight from the lip to the wheel-well wall, and the floor edge follows the wall along the whole opening. Before, the flange could pass through the wall, mostly near the sill and on shallow wells.
- Arches that reach above the bonnet or boot edge keep the wheel well under it.
- The inside of the wheel wells on the car templates changes by up to 7 cm, and the floor edge of the opening by up to 3 cm. The visible body side stays within 2 mm.

# Loftrig 0.18.0

Bug-fix release. Files from 0.17 open and are upgraded on load.

**Edits are kept**
- Changing a hard point keeps your station and spine edits. "Discard Station Edits" in the Package panel returns to the pure package shape.
- Rebuilds and Rejoin keep materials, UV maps, vertex groups, colour attributes, painted faces and smooth shading. They stay exact while the mesh topology is the same; when it changes they are transferred from the nearest old face and are approximate.
- A duplicated rig gets its own spine.
- Each colour scheme (panels, zones, face) remembers its own materials.

**Stations**
- Stations can be dragged past each other; loops, Select and Sync still match. The list is ordered along the spine.
- Add Station keeps custom loop shapes with their stations. New: Remove Station.
- Sync from Mesh changes only loops you edited.

**Joins**
- A part's or host's full rotation and scale is used. Rejoining an older file whose parts were rotated or scaled can therefore change its shape.
- Source rigs are kept by reference: renaming is safe, and Edit Source Rigs brings back a rig deleted from the scene.

**Other**
- Points and Segments work on nacelles.
- Structure Guide, Split Panels, Door Mirrors and Fit Wheels update their parts instead of adding copies, and follow station edits.
- Helmets, armour, weapons and shields appear at the 3D cursor.
- New buttons: Add Wheel, Update Car Wheels, Fit Wheels to Car, Zone Operation.
- Equal inputs give the same vertex numbering every time.
- The H-point sliders are described as what they are: a reference marker.
