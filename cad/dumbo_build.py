# Dumbo preliminary CAD generator for Autodesk Fusion (MECE 4611, Step 2)
# Run from Fusion: Utilities tab > Add-Ins > Scripts and Add-Ins > Scripts > "+" > pick this file > Run
# Builds in a NEW design (direct modeling, no timeline). Save it afterwards into your Dumbo project.
#
# Coordinate frame: X forward, Y left, Z up. All numbers below are millimetres.
# Edit the numbers in the PARAMETERS block and re-run to regenerate.

import adsk.core, adsk.fusion, traceback, math, os

# ============================ PARAMETERS (mm, degrees) ============================
# Servo (Hiwonder LX-16A body, without horn): 45.2 long x 24.7 wide x 29 tall, shaft out of top face
SERVO_L, SERVO_W, SERVO_H = 45.2, 24.7, 29.0
SERVO_SHAFT_OFFSET = 10.1      # shaft centre from one end, along the 45.2 length
SERVO_SHAFT_R, SERVO_SHAFT_LEN = 3.0, 4.0

# Body
CHASSIS_LEN, CHASSIS_WID, CHASSIS_T = 260.0, 180.0, 4.0
CHASSIS_Z = 52.0               # underside of chassis plate
BATTERY = (145.0, 85.0, 28.0)  # TalentCell 12 V 3000 mAh (verify with calipers)
PI = (85.0, 56.0, 17.0)        # Raspberry Pi 4B incl. ports
BUSLINKER = (45.0, 32.0, 12.0) # placeholder
BUCK = (60.0, 22.0, 14.0)      # placeholder for 10 A buck converter

# Hip pods (four corners)
POD_X, POD_Y = 85.0, 75.0      # pod centre positions (+/-)
CRANK_SERVO_DX = 30.0          # crank servo sits this far toward the body centre from the hip servo

# Legs
THIGH_LEN, SHANK_LEN = 70.0, 70.0
CRANK_LEN = 20.0
PUSHROD_ATTACH = 25.0          # pushrod attaches this far below the knee, along the shank
LINK_R, SHANK_R, CRANK_R, ROD_R, PIN_R = 5.0, 4.0, 3.0, 2.0, 3.0
FOOT_R = 8.0
HIP_NOMINAL_DEG = 15.0         # thigh forward of vertical in the starting pose
SHANK_NOMINAL_DEG = -10.0      # shank angle from vertical (negative = trailing)
HIP_LIMIT_DEG = 30.0           # +/- limit on the hip joint
CRANK_LIMIT_DEG = 60.0         # +/- limit on the crank joint

# Casters
CASTER_XY = (150.0, 130.0)     # contact points at +/- (300 x 260 mm support polygon)
CASTER_BALL_R, CASTER_ARM_R = 10.0, 5.0

# Reference STEP files to import and park beside the robot (skipped if not found)
STEP_FILES = [
    "~/Downloads/Lewansoul LX-16A Servo.stp",
    "~/Downloads/TalentCell Rechargeable Battery.STEP",
    "~/Downloads/Raspberry Pi 4 Model B.STEP",
]
# ==================================================================================

app = adsk.core.Application.get()
ui = app.userInterface
tmp = adsk.fusion.TemporaryBRepManager.get()

def mm(v):  # Fusion API works in cm
    return v / 10.0

# Shift everything up so the feet and caster balls sit on the ground plane (robot Z = 0)
_hip_z = CHASSIS_Z + CHASSIS_T + SERVO_SHAFT_OFFSET
_foot_z = _hip_z - THIGH_LEN * math.cos(math.radians(HIP_NOMINAL_DEG)) - SHANK_LEN * math.cos(math.radians(SHANK_NOMINAL_DEG))
GROUND_SHIFT = -(_foot_z - FOOT_R)

# Robot frame is X forward, Y left, Z up. Fusion's default is Y-up, so map (x, y, z) -> (x, z, -y).
def P(x, y, z):
    return adsk.core.Point3D.create(mm(x), mm(z + GROUND_SHIFT), mm(-y))

def V(x, y, z):
    return adsk.core.Vector3D.create(x, z, -y)

def new_comp(root, name):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ

def add_box(comp, center, dims, name=None):
    """Axis-aligned box: center (x,y,z) mm, dims (L along X, W along Y, H along Z) mm."""
    obb = adsk.core.OrientedBoundingBox3D.create(P(*center), V(1, 0, 0), V(0, 1, 0),
                                                 mm(dims[0]), mm(dims[1]), mm(dims[2]))  # V() maps into Y-up
    body = comp.bRepBodies.add(tmp.createBox(obb))
    if name:
        body.name = name
    return body

def add_cyl(comp, p1, p2, r, name=None):
    body = comp.bRepBodies.add(tmp.createCylinderOrCone(P(*p1), mm(r), P(*p2), mm(r)))
    if name:
        body.name = name
    return body

def add_sphere(comp, c, r, name=None):
    body = comp.bRepBodies.add(tmp.createSphere(P(*c), mm(r)))
    if name:
        body.name = name
    return body

def add_pin(comp, c, r, half_len, name):
    """Short cylinder along Y at point c, used as the joint axis reference."""
    return add_cyl(comp, (c[0], c[1] - half_len, c[2]), (c[0], c[1] + half_len, c[2]), r, name)

def cyl_face(body, occ):
    for f in body.faces:
        if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType:
            return f.createForAssemblyContext(occ)
    return None

def revolute(root, pin_body, pin_occ, other_occ, limit_deg=None, name=None):
    """As-built revolute joint between pin_occ and other_occ about the pin cylinder axis."""
    face = cyl_face(pin_body, pin_occ)
    geo = adsk.fusion.JointGeometry.createByNonPlanarFace(face, adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
    inp = root.asBuiltJoints.createInput(pin_occ, other_occ, geo)
    inp.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    j = root.asBuiltJoints.add(inp)
    if name:
        j.name = name
    if limit_deg is not None:
        lim = j.jointMotion.rotationLimits
        lim.isMinimumValueEnabled = True
        lim.minimumValue = -math.radians(limit_deg)
        lim.isMaximumValueEnabled = True
        lim.maximumValue = math.radians(limit_deg)
    return j

def add_servo(comp, shaft_point, shaft_dir, long_dir, name):
    """Servo box whose output shaft is at shaft_point, pointing along shaft_dir (unit, axis-aligned).
    long_dir is the unit direction of the 45.2 mm length. Shaft sits SERVO_SHAFT_OFFSET from the end
    that lies in the -long_dir direction."""
    sx, sy, sz = shaft_dir
    lx, ly, lz = long_dir
    # box centre = shaft point - (H/2) * shaft_dir + (L/2 - offset) * long_dir
    c = (shaft_point[0] - sx * SERVO_H / 2 + lx * (SERVO_L / 2 - SERVO_SHAFT_OFFSET),
         shaft_point[1] - sy * SERVO_H / 2 + ly * (SERVO_L / 2 - SERVO_SHAFT_OFFSET),
         shaft_point[2] - sz * SERVO_H / 2 + lz * (SERVO_L / 2 - SERVO_SHAFT_OFFSET))
    dims = [SERVO_W, SERVO_W, SERVO_W]
    for i, d in enumerate(long_dir):
        if abs(d) > 0.5:
            dims[i] = SERVO_L
    for i, d in enumerate(shaft_dir):
        if abs(d) > 0.5:
            dims[i] = SERVO_H
    add_box(comp, c, dims, name)
    tip = (shaft_point[0] + sx * SERVO_SHAFT_LEN, shaft_point[1] + sy * SERVO_SHAFT_LEN,
           shaft_point[2] + sz * SERVO_SHAFT_LEN)
    add_cyl(comp, shaft_point, tip, SERVO_SHAFT_R, name + " shaft")

def build_leg(root, chassis_occ, fx, fy, tag):
    """fx, fy = +1/-1 for front/rear and left/right. Leg plane is on the outer side of the pod."""
    hip_z = CHASSIS_Z + CHASSIS_T + SERVO_SHAFT_OFFSET   # hip servo stands on the chassis, shaft near its bottom end
    y_face = fy * (POD_Y + SERVO_W / 2)             # outer face of the pod
    y_leg = y_face + fy * (SERVO_SHAFT_LEN + LINK_R + 2)

    H = (fx * POD_X, y_leg, hip_z)                                   # hip pivot
    C = (fx * (POD_X - CRANK_SERVO_DX), y_leg, hip_z)                # crank pivot

    # Servos live in the chassis component (they are the fixed part of each pod)
    chassis = chassis_occ.component
    add_servo(chassis, (H[0], y_face, H[2]), (0, fy, 0), (0, 0, 1), f"Servo hip {tag}")
    add_servo(chassis, (C[0], y_face, C[2]), (0, fy, 0), (0, 0, 1), f"Servo crank {tag}")

    th = math.radians(HIP_NOMINAL_DEG)
    ph = math.radians(SHANK_NOMINAL_DEG)
    K = (H[0] + fx * THIGH_LEN * math.sin(th), y_leg, H[2] - THIGH_LEN * math.cos(th))   # knee
    su = (fx * math.sin(ph), 0, -math.cos(ph))                                            # shank unit
    F = (K[0] + SHANK_LEN * su[0], y_leg, K[2] + SHANK_LEN * su[2])                         # foot
    Pp = (K[0] + PUSHROD_ATTACH * su[0], y_leg, K[2] + PUSHROD_ATTACH * su[2])              # pushrod on shank
    T = (C[0], y_leg, C[2] - CRANK_LEN)                                                     # crank tip

    thigh = new_comp(root, f"Thigh {tag}")
    add_cyl(thigh.component, H, K, LINK_R, "thigh link")
    pin_H = add_pin(thigh.component, H, PIN_R, 6, "pin hip")
    pin_K = add_pin(thigh.component, K, PIN_R, 6, "pin knee")

    shank = new_comp(root, f"Shank {tag}")
    add_cyl(shank.component, K, F, SHANK_R, "shank link")
    add_sphere(shank.component, F, FOOT_R, "foot")
    pin_P = add_pin(shank.component, Pp, PIN_R, 6, "pin pushrod")

    crank = new_comp(root, f"Crank {tag}")
    add_cyl(crank.component, C, T, CRANK_R, "crank")
    pin_C = add_pin(crank.component, C, PIN_R, 6, "pin crank")
    pin_T = add_pin(crank.component, T, PIN_R, 6, "pin tip")

    rod = new_comp(root, f"Pushrod {tag}")
    add_cyl(rod.component, T, Pp, ROD_R, "pushrod")

    joints = [
        ("hip",   lambda: revolute(root, pin_H, thigh, chassis_occ, HIP_LIMIT_DEG,   f"Hip {tag}")),
        ("knee",  lambda: revolute(root, pin_K, thigh, shank,       None,            f"Knee {tag}")),
        ("crank", lambda: revolute(root, pin_C, crank, chassis_occ, CRANK_LIMIT_DEG, f"Crank {tag}")),
        ("tip",   lambda: revolute(root, pin_T, crank, rod,         None,            f"Crank tip {tag}")),
        ("rod",   lambda: revolute(root, pin_P, shank, rod,         None,            f"Pushrod {tag}")),
    ]
    problems = []
    for nm, fn in joints:
        try:
            fn()
        except Exception as e:
            problems.append(f"{tag} {nm}: {e}")
    return F[2], problems

def build_caster(root, fx, fy, tag, ground_z):
    occ = new_comp(root, f"Caster arm {tag}")
    root_pt = (fx * (CHASSIS_LEN / 2 - 15), fy * (CHASSIS_WID / 2 - 15), CHASSIS_Z + CHASSIS_T / 2)
    ball = (fx * CASTER_XY[0], fy * CASTER_XY[1], ground_z + CASTER_BALL_R)
    add_cyl(occ.component, root_pt, ball, CASTER_ARM_R, "arm")
    add_sphere(occ.component, ball, CASTER_BALL_R, "ball caster")

def import_refs(root):
    notes = []
    im = app.importManager
    for i, f in enumerate(STEP_FILES):
        path = os.path.expanduser(f)
        if not os.path.exists(path):
            notes.append(f"not found, skipped: {path}")
            continue
        try:
            opts = im.createSTEPImportOptions(path)
            opts.isViewFit = False
            before = root.occurrences.count
            im.importToTarget(opts, root)
            if root.occurrences.count > before:
                occ = root.occurrences.item(root.occurrences.count - 1)
                t = adsk.core.Matrix3D.create()
                t.translation = V(mm(-150 + 120 * i), mm(-350), 0)
                occ.transform = t
                occ.component.name = "REF " + os.path.basename(path)
        except Exception as e:
            notes.append(f"import failed for {os.path.basename(path)}: {e}")
    return notes

def run(context):
    try:
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.DirectDesignType
        design.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
        root = design.rootComponent
        # root component keeps the document name (set it when saving)

        # ---- chassis and electronics ----
        chassis = new_comp(root, "Chassis")
        add_box(chassis.component, (0, 0, CHASSIS_Z + CHASSIS_T / 2), (CHASSIS_LEN, CHASSIS_WID, CHASSIS_T), "chassis plate")
        chassis.isGrounded = True

        top = CHASSIS_Z + CHASSIS_T
        batt = new_comp(root, "Battery 12V 3000mAh")
        add_box(batt.component, (0, 0, top + BATTERY[2] / 2), BATTERY, "battery")

        pi = new_comp(root, "Raspberry Pi 4B")
        add_box(pi.component, (0, 0, top + BATTERY[2] + 8 + PI[2] / 2), PI, "pi")

        bl = new_comp(root, "BusLinker")
        add_box(bl.component, (0, CHASSIS_WID / 2 - 30, top + BUSLINKER[2] / 2), BUSLINKER, "buslinker")

        buck = new_comp(root, "DC-DC converter")
        add_box(buck.component, (0, -(CHASSIS_WID / 2 - 25), top + BUCK[2] / 2), BUCK, "buck")

        # ---- legs ----
        problems = []
        # switch on the timeline now: as-built joints only work in parametric mode
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        foot_z = 0
        for fx, fy, tag in ((1, 1, "FL"), (1, -1, "FR"), (-1, 1, "RL"), (-1, -1, "RR")):
            fz, pr = build_leg(root, chassis, fx, fy, tag)
            foot_z = fz - FOOT_R
            problems += pr

        # ---- casters (balls on the same ground plane as the feet) ----
        for fx, fy, tag in ((1, 1, "FL"), (1, -1, "FR"), (-1, 1, "RL"), (-1, -1, "RR")):
            build_caster(root, fx, fy, tag, foot_z)

        # ---- reference imports ----
        notes = import_refs(root)

        app.activeViewport.fit()
        msg = ["Dumbo skeleton built.",
               f"Feet and casters sit on the ground plane; body underside is {CHASSIS_Z + GROUND_SHIFT:.0f} mm above it.",
               "Drag a thigh or crank to test the leg, or right-click a joint > Drive Joint.",
               "Save this design into your Dumbo project (File > Save)."]
        if problems:
            msg.append("Joint problems:\n  " + "\n  ".join(problems))
        if notes:
            msg.append("Imports:\n  " + "\n  ".join(notes))
        ui.messageBox("\n\n".join(msg))
    except:
        ui.messageBox("Script failed:\n" + traceback.format_exc())
