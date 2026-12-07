# -*- coding: utf-8 -*-
#
#  PiCaseMiddle.py
#  Taller replacement MIDDLE SHELL for the CanaKit "Turbine" 3-piece
#  Raspberry Pi 5 case, sized to clear a ZDE ZP511 PCIe->M.2 NVMe HAT
#  plus the CanaKit PWM fan carried in the stock lid.
#
#  The stock TOP and stock BOTTOM are reused unmodified.  Port apertures
#  keep their stock height relative to the Pi PCB -- the extra height is
#  added ABOVE the ports, so the ring is stretched upward and the
#  cutouts do not move.
#
#  HOW TO USE
#    Edit the PARAMETERS block below, save, and re-run the script in
#    Fusion (Utilities > ADD-INS > Scripts and Add-Ins > PiCaseMiddle).
#    It deletes its previous result and rebuilds in a couple of seconds.
#
#  Pi 5 port positions are taken from Raspberry Pi Ltd drawing
#  RP-008347-DS-1 (raspberry-pi-5-mechanical-drawing).  All units mm.
#
import adsk.core
import adsk.fusion
import traceback
import math
import os

# =====================================================================
#  PARAMETERS
# =====================================================================

# ---- 1. STOCK SHELL FOOTPRINT  (measure these off your stock middle) --
OUTER_X             = 91.0    # overall length of the shell
OUTER_Y             = 62.0    # overall width of the shell
CORNER_R            = 3.0     # outside corner radius
WALL                = 2.4     # wall thickness
STOCK_RING_HEIGHT   = 17.0    # height of the STOCK middle part (reference)

# ---- 2. MATING INTERFACES --------------------------------------------
#   "inner_step" = wall is relieved on the INSIDE  -> outer skirt drops
#                  OVER a rim on the mating part
#   "outer_step" = wall is relieved on the OUTSIDE -> inner tongue goes
#                  UP/DOWN INTO a groove on the mating part
#   "none"       = flat butt joint
BOTTOM_LIP_MODE     = "inner_step"
BOTTOM_LIP_H        = 2.5     # how tall the bottom lip is
BOTTOM_LIP_T        = 1.2     # material left in the lip
TOP_LIP_MODE        = "outer_step"
TOP_LIP_H           = 2.5
TOP_LIP_T           = 1.2
FIT_CLEARANCE       = 0.25    # extra slop on lips (FDM/PLA). Resin: 0.15

# ---- 3. VERTICAL STACK  (Z = 0 is the BOTTOM FACE of this shell) ------
PCB_TOP_Z           = 3.5     # Pi PCB TOP surface above the shell's bottom face
HAT_PCB_ABOVE_PCB   = 11.0    # HAT PCB underside above Pi PCB top (std GPIO stack)
HAT_TOP_ABOVE_PCB   = 17.5    # highest point of HAT + SSD + screw head, above Pi PCB top
HAT_TO_FAN_GAP      = 5.0     # free air the fan needs to breathe
FAN_DROP_BELOW_LID  = 8.0     # how far the fan hangs below the lid seating plane
RING_HEIGHT_OVERRIDE = None   # set a number to force the height

# ---- 4. HAT FOOTPRINT  (drives an internal relief pocket if needed) ---
HAT_L               = 65.0    # HAT+ spec board length
HAT_W               = 56.5    # HAT+ spec board width (0.5 wider than the Pi!)
HAT_SIDE_CLEARANCE  = 0.5

# ---- 5. OPTIONAL FEATURES --------------------------------------------
SD_SLOT             = False   # microSD access notch (off: you boot from NVMe)
SD_OFFSET_Y         = 28.0    # from board origin, on the -X wall
SD_WIDTH            = 16.0
CABLE_NOTCH         = False   # notch in the top of the GPIO-side wall
CABLE_NOTCH_X       = 42.5    # from board origin
CABLE_NOTCH_W       = 14.0
CABLE_NOTCH_DEPTH   = 6.0
SIDE_VENTS          = False   # leave OFF: solid sides force fan air down
                              # through the board and out the tray vents
VENT_SLOT_W         = 2.5     # only used when SIDE_VENTS is True
VENT_PITCH          = 8.0
MAKE_FIT_COUPONS    = True    # small corner test prints of both lips
COUPON_SIZE         = 26.0
COUPON_BAND         = 8.0     # how much wall above/below the lip to keep

# ---- 6. EXPORT --------------------------------------------------------
EXPORT_DIR = "/Users/sajadahmadi/Library/CloudStorage/OneDrive-ClemsonUniversity/Projects/ACC/Raspberry pi box/export"
EXPORT_STEP = True
EXPORT_3MF  = True
EXPORT_STL  = True

# ---- 7. PORT APERTURES ------------------------------------------------
#  (name, wall, offset_from_board_origin, width, z_lo, z_hi)
#  z values are relative to the Pi PCB TOP surface.
#  The two micro-HDMI ports are only 13.4 mm apart, so their openings
#  are held to 11.0 mm -- that leaves a 2.4 mm web (= one wall
#  thickness) between them instead of an unprintable sliver.
PORTS = [
    ("usb_c",    "-Y", 11.2, 12.0, -0.5,  6.5),
    ("hdmi_0",   "-Y", 25.8, 11.0, -0.5,  6.5),
    ("hdmi_1",   "-Y", 39.2, 11.0, -0.5,  6.5),
    ("ethernet", "+X", 10.2, 17.0, -0.5, 14.5),
    ("usb_a_lo", "+X", 29.1, 15.0, -0.5, 16.5),
    ("usb_a_hi", "+X", 47.0, 15.0, -0.5, 16.5),
]

# =====================================================================
#  DERIVED
# =====================================================================
COMP_NAME = "PiCaseMiddleShell"
BODY_NAME = "MiddleShell"
BOARD_X, BOARD_Y = 85.0, 56.0

BOARD_X0 = (OUTER_X - BOARD_X) / 2.0
BOARD_Y0 = (OUTER_Y - BOARD_Y) / 2.0

CAV = (WALL, WALL, OUTER_X - WALL, OUTER_Y - WALL, max(CORNER_R - WALL, 0.4))
OUT = (0.0, 0.0, OUTER_X, OUTER_Y, CORNER_R)


def ring_height():
    if RING_HEIGHT_OVERRIDE:
        return float(RING_HEIGHT_OVERRIDE)
    need = PCB_TOP_Z + HAT_TOP_ABOVE_PCB + HAT_TO_FAN_GAP + FAN_DROP_BELOW_LID
    return max(need, STOCK_RING_HEIGHT)


def hat_relief():
    """How much the cavity must open up so a full-size HAT clears."""
    rx = max(0.0, ((HAT_L + 2 * HAT_SIDE_CLEARANCE) - (CAV[2] - CAV[0])) / 2.0)
    ry = max(0.0, ((HAT_W + 2 * HAT_SIDE_CLEARANCE) - (CAV[3] - CAV[1])) / 2.0)
    return rx, ry


# =====================================================================
#  HELPERS
# =====================================================================
def mm(v):
    """Fusion works internally in centimetres."""
    return v / 10.0


def pt(x, y, z=0.0):
    return adsk.core.Point3D.create(mm(x), mm(y), mm(z))


def inset(rect, d):
    """Shrink a rounded rect by d on every side (negative d grows it)."""
    x0, y0, x1, y1, r = rect
    return (x0 + d, y0 + d, x1 - d, y1 - d, max(r - d, 0.2))


def draw_rrect(sk, rect):
    x0, y0, x1, y1, r = rect
    r = max(0.0, min(r, (x1 - x0) / 2.0 - 1e-4, (y1 - y0) / 2.0 - 1e-4))
    lines = sk.sketchCurves.sketchLines
    if r <= 1e-4:
        lines.addTwoPointRectangle(pt(x0, y0), pt(x1, y1))
        return
    arcs = sk.sketchCurves.sketchArcs
    q = math.pi / 2.0
    lines.addByTwoPoints(pt(x0 + r, y0), pt(x1 - r, y0))
    lines.addByTwoPoints(pt(x1, y0 + r), pt(x1, y1 - r))
    lines.addByTwoPoints(pt(x1 - r, y1), pt(x0 + r, y1))
    lines.addByTwoPoints(pt(x0, y1 - r), pt(x0, y0 + r))
    arcs.addByCenterStartSweep(pt(x1 - r, y0 + r), pt(x1 - r, y0), q)
    arcs.addByCenterStartSweep(pt(x1 - r, y1 - r), pt(x1, y1 - r), q)
    arcs.addByCenterStartSweep(pt(x0 + r, y1 - r), pt(x0 + r, y1), q)
    arcs.addByCenterStartSweep(pt(x0 + r, y0 + r), pt(x0, y0 + r), q)


def new_sketch(comp, name):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = name
    sk.isComputeDeferred = True
    return sk


def pick_profile(sk, loops):
    """Pick the profile made of `loops` closed loops (2 = annulus)."""
    best = None
    for p in sk.profiles:
        if p.profileLoops.count == loops:
            a = p.areaProperties(adsk.fusion.CalculationAccuracy.LowCalculationAccuracy).area
            if best is None or a > best[0]:
                best = (a, p)
    if best:
        return best[1]
    # fall back to the largest profile in the sketch
    best = None
    for p in sk.profiles:
        a = p.areaProperties(adsk.fusion.CalculationAccuracy.LowCalculationAccuracy).area
        if best is None or a > best[0]:
            best = (a, p)
    return best[1] if best else None


def extrude_new(comp, prof, z0, z1, name=None):
    exts = comp.features.extrudeFeatures
    ei = exts.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    if abs(z0) > 1e-9:
        ei.startExtent = adsk.fusion.OffsetStartDefinition.create(
            adsk.core.ValueInput.createByReal(mm(z0)))
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(mm(z1 - z0)))
    f = exts.add(ei)
    b = f.bodies.item(0)
    if name:
        b.name = name
    return b


def combine(comp, target, tools, op):
    coll = adsk.core.ObjectCollection.create()
    for t in tools:
        coll.add(t)
    cf = comp.features.combineFeatures
    ci = cf.createInput(target, coll)
    ci.operation = op
    ci.isKeepToolBodies = False
    ci.isNewComponent = False
    return cf.add(ci)


def cut(comp, target, tools):
    return combine(comp, target, tools, adsk.fusion.FeatureOperations.CutFeatureOperation)


def get_body(comp, name):
    for b in comp.bRepBodies:
        if b.name == name:
            return b
    return comp.bRepBodies.item(0)


def box_body(comp, x0, y0, x1, y1, z0, z1, name):
    sk = new_sketch(comp, "sk_" + name)
    draw_rrect(sk, (x0, y0, x1, y1, 0.0))
    sk.isComputeDeferred = False
    return extrude_new(comp, pick_profile(sk, 1), z0, z1, name)


def annulus_body(comp, outer, inner, z0, z1, name):
    sk = new_sketch(comp, "sk_" + name)
    draw_rrect(sk, outer)
    draw_rrect(sk, inner)
    sk.isComputeDeferred = False
    return extrude_new(comp, pick_profile(sk, 2), z0, z1, name)


def translate(comp, body, dx, dy, dz):
    coll = adsk.core.ObjectCollection.create()
    coll.add(body)
    mf = comp.features.moveFeatures
    try:
        mi = mf.createInput2(coll)
        mi.defineAsTranslateXYZ(adsk.core.ValueInput.createByReal(mm(dx)),
                                adsk.core.ValueInput.createByReal(mm(dy)),
                                adsk.core.ValueInput.createByReal(mm(dz)), True)
        mf.add(mi)
    except Exception:
        tr = adsk.core.Matrix3D.create()
        tr.translation = adsk.core.Vector3D.create(mm(dx), mm(dy), mm(dz))
        mf.add(mf.createInput(coll, tr))


def check_webs(ports):
    """Wall left standing between neighbouring apertures on each face."""
    out = []
    for side in ("-Y", "+X", "-X"):
        items = sorted([p for p in ports if p[1] == side], key=lambda q: q[2])
        for a, b in zip(items, items[1:]):
            out.append((a[0], b[0],
                        (b[2] - b[3] / 2.0) - (a[2] + a[3] / 2.0)))
    return out


def wipe(comp):
    """Clear anything left from a previous run of this script."""
    for i in range(comp.bRepBodies.count - 1, -1, -1):
        try:
            comp.bRepBodies.item(i).deleteMe()
        except Exception:
            pass
    for i in range(comp.sketches.count - 1, -1, -1):
        try:
            comp.sketches.item(i).deleteMe()
        except Exception:
            pass


# =====================================================================
#  BUILD
# =====================================================================
def build_shell(comp, H, tag):
    """Plain tube + HAT relief + both mating lips. No port apertures."""
    rx, ry = hat_relief()

    sk = new_sketch(comp, "sk_%s_shell" % tag)
    draw_rrect(sk, OUT)
    draw_rrect(sk, CAV)
    sk.isComputeDeferred = False
    extrude_new(comp, pick_profile(sk, 2), 0.0, H, tag)

    # local relief so a full-size HAT (65 x 56.5) clears the inner walls
    if rx > 0.01 or ry > 0.01:
        relief = (CAV[0] - rx, CAV[1] - ry, CAV[2] + rx, CAV[3] + ry,
                  max(CAV[4] - max(rx, ry), 0.3))
        t = box_body(comp, relief[0], relief[1], relief[2], relief[3],
                     PCB_TOP_Z + HAT_PCB_ABOVE_PCB - 1.0, H + 1.0,
                     "tool_%s_relief" % tag)
        cut(comp, get_body(comp, tag), [t])

    for mode, lip_t, lip_h, z0, z1, nm in (
            (BOTTOM_LIP_MODE, BOTTOM_LIP_T, BOTTOM_LIP_H,
             -1.0, BOTTOM_LIP_H, "bl"),
            (TOP_LIP_MODE, TOP_LIP_T, TOP_LIP_H,
             H - TOP_LIP_H, H + 1.0, "tl")):
        step = (WALL - lip_t) + FIT_CLEARANCE
        if mode == "inner_step":
            t = annulus_body(comp, inset(CAV, -step), CAV, z0, z1,
                             "tool_%s_%s" % (tag, nm))
        elif mode == "outer_step":
            t = annulus_body(comp, OUT, inset(OUT, step), z0, z1,
                             "tool_%s_%s" % (tag, nm))
        else:
            continue
        cut(comp, get_body(comp, tag), [t])

    return get_body(comp, tag)


def build(comp):
    """The real part: shell + port apertures."""
    H = ring_height()
    rx, ry = hat_relief()
    build_shell(comp, H, BODY_NAME)

    ports = list(PORTS)
    if SD_SLOT:
        ports.append(("microsd", "-X", SD_OFFSET_Y, SD_WIDTH, -2.4, 0.2))

    tools = []
    for name, side, off, w, zlo, zhi in ports:
        z0, z1 = PCB_TOP_Z + zlo, PCB_TOP_Z + zhi
        if side == "-Y":
            c = BOARD_X0 + off
            tools.append(box_body(comp, c - w / 2.0, -1.0, c + w / 2.0,
                                  WALL + ry + 1.0, z0, z1, "tool_" + name))
        elif side == "+X":
            c = BOARD_Y0 + off
            tools.append(box_body(comp, OUTER_X - WALL - rx - 1.0, c - w / 2.0,
                                  OUTER_X + 1.0, c + w / 2.0,
                                  z0, z1, "tool_" + name))
        elif side == "-X":
            c = BOARD_Y0 + off
            tools.append(box_body(comp, -1.0, c - w / 2.0, WALL + rx + 1.0,
                                  c + w / 2.0, z0, z1, "tool_" + name))

    if CABLE_NOTCH:
        c = BOARD_X0 + CABLE_NOTCH_X
        tools.append(box_body(comp, c - CABLE_NOTCH_W / 2.0,
                              OUTER_Y - WALL - ry - 1.0,
                              c + CABLE_NOTCH_W / 2.0, OUTER_Y + 1.0,
                              H - CABLE_NOTCH_DEPTH, H + 1.0, "tool_cable"))

    if SIDE_VENTS:
        z0 = PCB_TOP_Z + HAT_TOP_ABOVE_PCB + 2.0
        z1 = H - TOP_LIP_H - 2.0
        if z1 - z0 > 3.0:
            n = max(int((OUTER_X - 24.0) // VENT_PITCH), 0)
            x0 = (OUTER_X - (n - 1) * VENT_PITCH) / 2.0
            for i in range(n):
                cx = x0 + i * VENT_PITCH
                for j, (ya, yb) in enumerate(((-1.0, WALL + ry + 1.0),
                                              (OUTER_Y - WALL - ry - 1.0,
                                               OUTER_Y + 1.0))):
                    tools.append(box_body(
                        comp, cx - VENT_SLOT_W / 2.0, ya,
                        cx + VENT_SLOT_W / 2.0, yb, z0, z1,
                        "tool_vent_%d_%d" % (i, j)))

    if tools:
        cut(comp, get_body(comp, BODY_NAME), tools)
    return H


def make_coupons(comp, H):
    """Corner test pieces -- print these first to check the lip fit
    against your real tray and lid before committing to the full ring."""
    made = []
    for tag, z0, z1, slot in (
            ("CouponBottom", -1.0, BOTTOM_LIP_H + COUPON_BAND, 0),
            ("CouponTop", H - TOP_LIP_H - COUPON_BAND, H + 1.0, 1)):
        build_shell(comp, H, tag)
        keep = box_body(comp, -1.0, -1.0, COUPON_SIZE, COUPON_SIZE,
                        z0, z1, "tool_keep_" + tag)
        combine(comp, get_body(comp, tag), [keep],
                adsk.fusion.FeatureOperations.IntersectFeatureOperation)
        translate(comp, get_body(comp, tag),
                  OUTER_X + 12.0 + slot * (COUPON_SIZE + 12.0), 0.0,
                  -max(z0, 0.0))
        made.append(tag)
    return made


def export(design, comp):
    if not (EXPORT_STEP or EXPORT_3MF or EXPORT_STL):
        return []
    try:
        os.makedirs(EXPORT_DIR, exist_ok=True)
    except Exception:
        return []
    em = design.exportManager
    out = []
    base = os.path.join(EXPORT_DIR, "pi5_middle_shell")
    if EXPORT_STEP:
        try:
            em.execute(em.createSTEPExportOptions(base + ".step", comp))
            out.append(base + ".step")
        except Exception:
            pass
    if EXPORT_3MF:
        try:
            o = em.createC3MFExportOptions(comp, base + ".3mf")
            o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
            em.execute(o)
            out.append(base + ".3mf")
        except Exception:
            pass
    if EXPORT_STL:
        for b in comp.bRepBodies:
            p = os.path.join(EXPORT_DIR, "pi5_" + b.name + ".stl")
            try:
                o = em.createSTLExportOptions(b, p)
                o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
                em.execute(o)
                out.append(p)
            except Exception:
                pass
    return out


# =====================================================================
def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface

        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
            design = adsk.fusion.Design.cast(app.activeProduct)
        # Direct modelling: no timeline, so re-running the script wipes
        # cleanly instead of piling up features.
        try:
            design.designType = adsk.fusion.DesignTypes.DirectDesignType
        except Exception:
            pass
        design.unitsManager.distanceDisplayUnits = \
            adsk.fusion.DistanceUnits.MillimeterDistanceUnits

        comp = design.rootComponent
        wipe(comp)

        H = build(comp)

        coupons = []
        if MAKE_FIT_COUPONS:
            try:
                coupons = make_coupons(comp, H)
            except Exception:
                coupons = ["FAILED: " + traceback.format_exc().splitlines()[-1]]

        files = export(design, comp)

        try:
            app.activeViewport.fit()
        except Exception:
            pass

        rx, ry = hat_relief()
        msg = [
            "MIDDLE SHELL BUILT",
            "",
            "Height          : {:.2f} mm   (stock {:.1f} mm, +{:.2f} mm)".format(
                H, STOCK_RING_HEIGHT, H - STOCK_RING_HEIGHT),
            "Footprint       : {:.1f} x {:.1f} mm, wall {:.1f} mm".format(
                OUTER_X, OUTER_Y, WALL),
            "",
            "Stack from the shell's bottom face:",
            "  Pi PCB top    : {:.2f}".format(PCB_TOP_Z),
            "  HAT PCB under : {:.2f}".format(PCB_TOP_Z + HAT_PCB_ABOVE_PCB),
            "  HAT + SSD top : {:.2f}".format(PCB_TOP_Z + HAT_TOP_ABOVE_PCB),
            "  Fan underside : {:.2f}".format(H - FAN_DROP_BELOW_LID),
            "  Air gap       : {:.2f} mm".format(HAT_TO_FAN_GAP),
            "",
            "HAT relief pocket: X {:.2f} mm / side, Y {:.2f} mm / side".format(rx, ry),
            "",
            "Wall left between neighbouring apertures:",
        ] + [
            "  {:<9} - {:<9} : {:5.2f} mm{}".format(
                a, b, g, "   <-- TOO THIN" if g < 1.2 else "")
            for a, b, g in check_webs(PORTS)
        ] + [
            "",
            "Fit coupons     : {}".format(", ".join(coupons) if coupons else "none"),
            "",
            "Exported {} file(s)".format(len(files)),
        ]
        ui.messageBox("\n".join(msg), "PiCaseMiddle")

    except:
        if ui:
            ui.messageBox("PiCaseMiddle failed:\n{}".format(traceback.format_exc()))
