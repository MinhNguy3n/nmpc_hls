# Motor mount for a 2216 motor on a YZC-131 load cell (thrust stand, procedure section 5).
#
# Run:  freecadcmd -c "exec(open('motor_mount_yzc131.py').read())"
#       (from this folder; writes motor_mount_yzc131.step and .stl next to this file)
#
# Frame (mm): motor axis = z through the origin; the motor hangs below the plate (z < 0),
# its four M3 screws come in from the top. The load cell lies along -x on top of the flange
# (z > H), on the motor axis's centre line (y = 0), so the thrust line lies in the cell's
# symmetry plane. The two M4 screws go up from below the flange into the cell's tapped holes.
#
#      z ^            flange (cell sits on top, M4 from below)
#        |   ______________
#        |  |______________|____
#        |               |wall|
#        |               |    |__________________________ plate (motor below, M3 from top)
#        |               |___/___________________________|
#        +--------------------------------------------------> x
#            -50   -45   -35  -28 -22          0 (motor axis)   +18
#
# Every part is an extrusion along y of the profile above, plus holes along z, so it prints
# lying on its side (y face on the bed): the thrust then loads the part within its layers.
import os, math
import Part, FreeCAD
V = FreeCAD.Vector

# ---- parameters ------------------------------------------------------------------------
W = 32.0             # width along y (whole part)
T_PLATE = 5.0        # motor plate thickness
PLATE_X = (-28.0, 18.0)
CENTRE_HOLE_D = 8.0  # clearance for the shaft end / circlip under the motor
SLOT_R = (7.0, 11.0) # slot centre line, radial range: covers hole circles d16 (r8) and d20 (r10) +-1 mm
SLOT_W = 3.4         # M3 clearance
SLOT_ANGLES = (45.0, 135.0, 225.0, 315.0)
WALL_X = (-28.0, -22.0)
H = 40.0             # height of the flange top (cell seat) above the plate bottom
T_FLANGE = 8.0
FLANGE_X = (-50.0, -22.0)
CELL_HOLES_X = (-35.0, -45.0)   # 10 mm apart, the YZC-131's pitch
CELL_HOLE_D = 4.5    # M4 clearance
CBORE_D, CBORE_DEPTH = 8.0, 4.5 # M4 socket head (7 mm) from below
CHAMFER_PLATE = 6.0  # inside corner plate / wall
CHAMFER_FLANGE = 3.0 # inside corner wall / flange underside

HERE = os.path.dirname(os.path.abspath(__file__)) if '__file__' in globals() else os.getcwd()

def box(x0, x1, z0, z1):
    return Part.makeBox(x1 - x0, W, z1 - z0, V(x0, -W / 2, z0))

def prism(pts_xz):
    """Triangle in the x-z plane, extruded over the full width."""
    w = Part.makePolygon([V(x, -W / 2, z) for x, z in pts_xz] + [V(pts_xz[0][0], -W / 2, pts_xz[0][1])])
    return Part.Face(w).extrude(V(0, W, 0))

def cyl_z(d, x, y, z0, z1):
    return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0), V(0, 0, 1))

def slot_z(r0, r1, w, ang_deg, z0, z1):
    a = math.radians(ang_deg)
    p0 = V(r0 * math.cos(a), r0 * math.sin(a), z0)
    p1 = V(r1 * math.cos(a), r1 * math.sin(a), z0)
    d = p1 - p0
    n = V(-math.sin(a), math.cos(a), 0) * (w / 2)
    rect = Part.Face(Part.makePolygon([p0 + n, p1 + n, p1 - n, p0 - n, p0 + n])).extrude(V(0, 0, z1 - z0))
    return rect.fuse([cyl_z(w, p0.x, p0.y, z0, z1), cyl_z(w, p1.x, p1.y, z0, z1)])

body = box(*PLATE_X, 0.0, T_PLATE)
body = body.fuse(box(*WALL_X, 0.0, H))
body = body.fuse(box(*FLANGE_X, H - T_FLANGE, H))
body = body.fuse(prism([(WALL_X[1], T_PLATE), (WALL_X[1] + CHAMFER_PLATE, T_PLATE), (WALL_X[1], T_PLATE + CHAMFER_PLATE)]))
body = body.fuse(prism([(WALL_X[0], H - T_FLANGE), (WALL_X[0] - CHAMFER_FLANGE, H - T_FLANGE), (WALL_X[0], H - T_FLANGE - CHAMFER_FLANGE)]))
body = body.removeSplitter()

cuts = [cyl_z(CENTRE_HOLE_D, 0, 0, -1, T_PLATE + 1)]
cuts += [slot_z(SLOT_R[0], SLOT_R[1], SLOT_W, a, -1, T_PLATE + 1) for a in SLOT_ANGLES]
for x in CELL_HOLES_X:
    cuts.append(cyl_z(CELL_HOLE_D, x, 0, H - T_FLANGE - 1, H + 1))
    cuts.append(cyl_z(CBORE_D, x, 0, H - T_FLANGE - 1, H - T_FLANGE + CBORE_DEPTH))
for c in cuts:
    body = body.cut(c)
body = body.removeSplitter()

assert body.isValid() and len(body.Solids) == 1, "model is not one valid solid"
step = os.path.join(HERE, 'motor_mount_yzc131.step')
stl = os.path.join(HERE, 'motor_mount_yzc131.stl')
body.exportStep(step)
import Mesh, MeshPart
mesh = MeshPart.meshFromShape(Shape=body, LinearDeflection=0.02, AngularDeflection=0.1)
mesh.write(stl)
print('solid ok: volume %.0f mm3, bbox %s' % (body.Volume, body.BoundBox))
print('wrote', step, 'and', stl)
