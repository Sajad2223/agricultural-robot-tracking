"""Generate the DWM1001-DEV tripod enclosure and export print files.

Run this script from Autodesk Fusion's Scripts and Add-Ins dialog.  Dimensions
are declared in millimetres below, duplicated as Fusion user parameters, and
used to build direct B-Rep components that are easy to inspect and modify.
"""

from __future__ import annotations

import os
import traceback

import adsk.core
import adsk.fusion


SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
PROJECT_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
RESULTS_DIR = os.path.join(PROJECT_DIR, "results")
MESH_DIR = os.path.join(RESULTS_DIR, "print_files")
PREVIEW_DIR = os.path.join(RESULTS_DIR, "previews")

# Primary fit dimensions (mm).
BOARD_LENGTH = 62.0
BOARD_WIDTH = 43.0
BOARD_THICKNESS = 1.6
BATTERY_LENGTH = 51.0
BATTERY_WIDTH = 34.5
BATTERY_THICKNESS = 6.3

# Enclosure and print-fit parameters (mm).
BODY_LENGTH = 70.0
BODY_WIDTH = 56.0
BODY_HEIGHT = 27.0
CORNER_RADIUS = 4.0
WALL = 2.5
BOARD_FLOOR_Z = 12.0
BOARD_STANDOFF = 1.5
LID_THICKNESS = 2.4
LID_LIP_DEPTH = 1.8
CLEARANCE = 0.5
DRAWER_CLEARANCE = 0.4
TRIPOD_SCREW_DIAMETER = 6.8
TRIPOD_NUT_POCKET_LENGTH = 13.2
TRIPOD_NUT_POCKET_WIDTH = 11.5
TRIPOD_NUT_POCKET_DEPTH = 5.8


def mm(value: float) -> float:
    """Convert millimetres to Fusion's internal centimetre units."""
    return value / 10.0


def box(
    manager: adsk.fusion.TemporaryBRepManager,
    x0: float,
    y0: float,
    z0: float,
    length: float,
    width: float,
    height: float,
) -> adsk.fusion.BRepBody:
    """Create an axis-aligned temporary box from millimetre dimensions."""
    center = adsk.core.Point3D.create(
        mm(x0 + length / 2), mm(y0 + width / 2), mm(z0 + height / 2)
    )
    bounds = adsk.core.OrientedBoundingBox3D.create(
        center,
        adsk.core.Vector3D.create(1, 0, 0),
        adsk.core.Vector3D.create(0, 1, 0),
        mm(length),
        mm(width),
        mm(height),
    )
    return manager.createBox(bounds)


def cylinder(
    manager: adsk.fusion.TemporaryBRepManager,
    x: float,
    y: float,
    z0: float,
    height: float,
    radius: float,
) -> adsk.fusion.BRepBody:
    """Create a vertical temporary cylinder from millimetre dimensions."""
    start = adsk.core.Point3D.create(mm(x), mm(y), mm(z0))
    end = adsk.core.Point3D.create(mm(x), mm(y), mm(z0 + height))
    return manager.createCylinderOrCone(start, mm(radius), end, mm(radius))


def union(
    manager: adsk.fusion.TemporaryBRepManager,
    target: adsk.fusion.BRepBody,
    tool: adsk.fusion.BRepBody,
) -> None:
    """Union a tool body into a temporary target body."""
    if not manager.booleanOperation(
        target, tool, adsk.fusion.BooleanTypes.UnionBooleanType
    ):
        raise RuntimeError("Fusion failed to union temporary bodies")


def cut(
    manager: adsk.fusion.TemporaryBRepManager,
    target: adsk.fusion.BRepBody,
    tool: adsk.fusion.BRepBody,
) -> None:
    """Subtract a tool body from a temporary target body."""
    if not manager.booleanOperation(
        target, tool, adsk.fusion.BooleanTypes.DifferenceBooleanType
    ):
        raise RuntimeError("Fusion failed to subtract temporary bodies")


def rounded_box(
    manager: adsk.fusion.TemporaryBRepManager,
    x0: float,
    y0: float,
    z0: float,
    length: float,
    width: float,
    height: float,
    radius: float,
) -> adsk.fusion.BRepBody:
    """Create a rounded rectangular prism using boxes and corner cylinders."""
    if radius <= 0:
        return box(manager, x0, y0, z0, length, width, height)

    body = box(manager, x0 + radius, y0, z0, length - 2 * radius, width, height)
    union(
        manager,
        body,
        box(manager, x0, y0 + radius, z0, length, width - 2 * radius, height),
    )
    for x in (x0 + radius, x0 + length - radius):
        for y in (y0 + radius, y0 + width - radius):
            union(manager, body, cylinder(manager, x, y, z0, height, radius))
    return body


def add_component(
    root: adsk.fusion.Component,
    name: str,
    translation_mm: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> tuple[adsk.fusion.Occurrence, adsk.fusion.Component]:
    """Add and name a component occurrence at a millimetre translation."""
    transform = adsk.core.Matrix3D.create()
    transform.translation = adsk.core.Vector3D.create(
        mm(translation_mm[0]), mm(translation_mm[1]), mm(translation_mm[2])
    )
    occurrence = root.occurrences.addNewComponent(transform)
    occurrence.component.name = name
    return occurrence, occurrence.component


def add_user_parameters(design: adsk.fusion.Design) -> None:
    """Expose the critical source dimensions in the Fusion parameter table."""
    parameters = {
        "boardLength": (BOARD_LENGTH, "DWM1001-DEV nominal board length"),
        "boardWidth": (BOARD_WIDTH, "DWM1001-DEV nominal board width"),
        "batteryLength": (BATTERY_LENGTH, "EEMB 603449 measured nominal length"),
        "batteryWidth": (BATTERY_WIDTH, "EEMB 603449 measured nominal width"),
        "batteryThickness": (
            BATTERY_THICKNESS,
            "EEMB 603449 measured nominal thickness; verify each pouch cell",
        ),
        "bodyLength": (BODY_LENGTH, "Finished enclosure body length"),
        "bodyWidth": (BODY_WIDTH, "Finished enclosure body width"),
        "bodyHeight": (BODY_HEIGHT, "Main enclosure body height"),
        "wallThickness": (WALL, "Nominal FDM wall thickness"),
        "fitClearance": (CLEARANCE, "General diametral/edge fit allowance"),
        "drawerClearance": (DRAWER_CLEARANCE, "Battery drawer sliding clearance"),
    }
    user_parameters = design.userParameters
    for name, (value, comment) in parameters.items():
        user_parameters.add(
            name, adsk.core.ValueInput.createByString(f"{value} mm"), "mm", comment
        )


def build_body(
    manager: adsk.fusion.TemporaryBRepManager,
    component: adsk.fusion.Component,
) -> adsk.fusion.BRepBody:
    """Build the shell, board chamber, battery bay, and tripod interface."""
    body = rounded_box(
        manager,
        -BODY_LENGTH / 2,
        -BODY_WIDTH / 2,
        0,
        BODY_LENGTH,
        BODY_WIDTH,
        BODY_HEIGHT,
        CORNER_RADIUS,
    )

    # Open PCB chamber. The 65 x 46 mm pocket leaves 1.5 mm around the PCB.
    board_cavity = rounded_box(
        manager, -32.5, -23.0, BOARD_FLOOR_Z, 65.0, 46.0, 16.0, 1.5
    )
    cut(manager, body, board_cavity)

    # Side-loading battery drawer bay. It opens through the +X wall.
    battery_bay = box(manager, -30.0, -12.3, 2.5, 65.5, 37.8, 8.8)
    cut(manager, body, battery_bay)

    # Cable chase from the drawer bay into the PCB chamber.
    cable_chase = rounded_box(manager, 20.0, 15.0, 10.4, 10.0, 7.0, 3.2, 1.0)
    cut(manager, body, cable_chase)

    # Oversized USB/service opening on the -X wall.
    usb_opening = rounded_box(manager, -35.5, -19.5, 14.0, 4.0, 16.0, 9.0, 1.5)
    cut(manager, body, usb_opening)

    # 1/4-20 nut pocket is offset from the battery bay so the case stays compact.
    nut_pocket = box(
        manager,
        -TRIPOD_NUT_POCKET_LENGTH / 2,
        -25.2,
        -0.1,
        TRIPOD_NUT_POCKET_LENGTH,
        TRIPOD_NUT_POCKET_WIDTH,
        TRIPOD_NUT_POCKET_DEPTH + 0.1,
    )
    cut(manager, body, nut_pocket)
    screw_passage = cylinder(
        manager,
        0.0,
        -19.45,
        -0.2,
        12.4,
        TRIPOD_SCREW_DIAMETER / 2,
    )
    cut(manager, body, screw_passage)

    # Lid screw pilot holes in solid corner towers.
    for x in (-29.5, 29.5):
        for y in (-24.5, 24.5):
            cut(manager, body, cylinder(manager, x, y, 19.5, 8.0, 1.1))

    # Four PCB edge supports keep underside solder joints off the shelf.
    for x in (-28.5, 28.5):
        for y in (-19.5, 19.5):
            pad = rounded_box(
                manager,
                x - 2.0,
                y - 2.0,
                BOARD_FLOOR_Z,
                4.0,
                4.0,
                BOARD_STANDOFF,
                0.8,
            )
            union(manager, body, pad)

    persistent = component.bRepBodies.add(body)
    persistent.name = "Main Enclosure Body"
    return persistent


def build_lid(
    manager: adsk.fusion.TemporaryBRepManager,
    component: adsk.fusion.Component,
) -> adsk.fusion.BRepBody:
    """Build a screw-retained lid with an alignment lip and RF/LED vents."""
    lid = rounded_box(
        manager,
        -BODY_LENGTH / 2,
        -BODY_WIDTH / 2,
        0,
        BODY_LENGTH,
        BODY_WIDTH,
        LID_THICKNESS,
        CORNER_RADIUS,
    )

    lip_outer = rounded_box(manager, -32.1, -22.6, -LID_LIP_DEPTH, 64.2, 45.2, LID_LIP_DEPTH, 1.4)
    lip_inner = rounded_box(manager, -29.8, -20.3, -LID_LIP_DEPTH - 0.1, 59.6, 40.6, LID_LIP_DEPTH + 0.2, 0.8)
    cut(manager, lip_outer, lip_inner)
    union(manager, lid, lip_outer)

    # Counterbored M2.5 clearance holes.
    for x in (-29.5, 29.5):
        for y in (-24.5, 24.5):
            cut(manager, lid, cylinder(manager, x, y, -LID_LIP_DEPTH - 0.2, 4.7, 1.5))
            cut(manager, lid, cylinder(manager, x, y, 1.1, 1.5, 3.0))

    # Slots over the antenna end reduce dielectric loading and expose status light.
    for y in (-15.0, -9.0, -3.0, 3.0, 9.0, 15.0):
        vent = rounded_box(manager, 16.0, y - 1.1, -0.2, 15.0, 2.2, 2.8, 1.0)
        cut(manager, lid, vent)
    led_window = rounded_box(manager, -10.0, -1.8, -0.2, 18.0, 3.6, 2.8, 1.4)
    cut(manager, lid, led_window)

    # Approximate tool-access points above the two on-board pushbuttons.
    for y in (9.0, 16.0):
        cut(manager, lid, cylinder(manager, 27.0, y, -0.2, 2.8, 2.6))

    persistent = component.bRepBodies.add(lid)
    persistent.name = "Vented Top Lid"
    return persistent


def build_drawer(
    manager: adsk.fusion.TemporaryBRepManager,
    component: adsk.fusion.Component,
) -> adsk.fusion.BRepBody:
    """Build the tool-free battery drawer with a protected pouch-cell pocket."""
    drawer = rounded_box(manager, -28.0, -18.7, 0.0, 56.0, 37.4, 1.2, 1.2)

    # Side rails and back stop retain the pouch without compressing it.
    union(manager, drawer, box(manager, -28.0, -18.7, 1.2, 55.0, 1.2, 7.0))
    union(manager, drawer, box(manager, -28.0, 17.5, 1.2, 55.0, 1.2, 7.0))
    union(manager, drawer, box(manager, -28.0, -17.5, 1.2, 1.2, 35.0, 7.0))

    # External pull face includes a finger relief and flexible detent bumps.
    face = rounded_box(manager, 28.0, -19.8, -0.7, 3.0, 39.6, 10.3, 1.4)
    finger_relief = cylinder(manager, 31.0, 0.0, 2.0, 4.8, 5.0)
    cut(manager, face, finger_relief)
    union(manager, drawer, face)
    for y in (-18.3, 18.3):
        union(manager, drawer, cylinder(manager, 26.5, y, 5.0, 2.0, 0.65))

    persistent = component.bRepBodies.add(drawer)
    persistent.name = "Battery Drawer"
    return persistent


def build_reference_parts(
    manager: adsk.fusion.TemporaryBRepManager,
    root: adsk.fusion.Component,
) -> tuple[adsk.fusion.Occurrence, adsk.fusion.Occurrence]:
    """Add non-printing PCB and battery envelopes for fit inspection."""
    board_occurrence, board_component = add_component(
        root, "REFERENCE - DWM1001-DEV", (0.0, 0.0, BOARD_FLOOR_Z + BOARD_STANDOFF)
    )
    board = rounded_box(
        manager,
        -BOARD_LENGTH / 2,
        -BOARD_WIDTH / 2,
        0.0,
        BOARD_LENGTH,
        BOARD_WIDTH,
        BOARD_THICKNESS,
        1.0,
    )
    union(manager, board, box(manager, 16.0, -18.0, BOARD_THICKNESS, 14.0, 36.0, 7.5))
    union(manager, board, box(manager, -33.0, -19.0, 0.0, 3.0, 12.0, 6.0))
    board_body = board_component.bRepBodies.add(board)
    board_body.name = "DWM1001-DEV Keepout Envelope"

    battery_occurrence, battery_component = add_component(
        root, "REFERENCE - EEMB 603449 Battery", (7.0, 6.6, 3.9)
    )
    battery = rounded_box(
        manager,
        -BATTERY_LENGTH / 2,
        -BATTERY_WIDTH / 2,
        0.0,
        BATTERY_LENGTH,
        BATTERY_WIDTH,
        BATTERY_THICKNESS,
        2.5,
    )
    battery_body = battery_component.bRepBodies.add(battery)
    battery_body.name = "Battery Maximum Envelope"
    return board_occurrence, battery_occurrence


def export_component(
    export_manager: adsk.fusion.ExportManager,
    body: adsk.fusion.BRepBody,
    filename_base: str,
) -> list[str]:
    """Export one printable body to high-refinement STL and 3MF."""
    exported: list[str] = []
    stl_path = os.path.join(MESH_DIR, f"{filename_base}.stl")
    stl_options = export_manager.createSTLExportOptions(body, stl_path)
    stl_options.sendToPrintUtility = False
    stl_options.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
    if export_manager.execute(stl_options):
        exported.append(stl_path)

    if hasattr(export_manager, "createC3MFExportOptions"):
        three_mf_path = os.path.join(MESH_DIR, f"{filename_base}.3mf")
        three_mf_options = export_manager.createC3MFExportOptions(body, three_mf_path)
        three_mf_options.sendToPrintUtility = False
        three_mf_options.meshRefinement = (
            adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        )
        if export_manager.execute(three_mf_options):
            exported.append(three_mf_path)
    return exported


def save_previews(
    app: adsk.core.Application,
    lid_occurrence: adsk.fusion.Occurrence,
    drawer_occurrence: adsk.fusion.Occurrence,
) -> list[str]:
    """Save assembled and exploded viewport images, then restore assembly state."""
    viewport = app.activeViewport
    viewport.viewOrientation = adsk.core.ViewOrientations.IsoTopRightViewOrientation
    viewport.fit()
    app.activeViewport.refresh()
    assembled_path = os.path.join(PREVIEW_DIR, "dwm1001_tripod_enclosure_assembled.png")
    viewport.saveAsImageFile(assembled_path, 1800, 1350)

    lid_original = lid_occurrence.transform.copy()
    drawer_original = drawer_occurrence.transform.copy()
    lid_exploded = lid_original.copy()
    lid_exploded.translation = adsk.core.Vector3D.create(0, 0, mm(42.0))
    drawer_exploded = drawer_original.copy()
    drawer_exploded.translation = adsk.core.Vector3D.create(mm(31.0), mm(6.6), mm(2.7))
    lid_occurrence.transform = lid_exploded
    drawer_occurrence.transform = drawer_exploded
    viewport.fit()
    viewport.refresh()
    exploded_path = os.path.join(PREVIEW_DIR, "dwm1001_tripod_enclosure_exploded.png")
    viewport.saveAsImageFile(exploded_path, 1800, 1350)

    lid_occurrence.transform = lid_original
    drawer_occurrence.transform = drawer_original
    viewport.fit()
    viewport.refresh()
    return [assembled_path, exploded_path]


def run(_context: object) -> None:
    """Create the complete Fusion assembly and export its deliverables."""
    ui = None
    try:
        os.makedirs(MESH_DIR, exist_ok=True)
        os.makedirs(PREVIEW_DIR, exist_ok=True)

        app = adsk.core.Application.get()
        ui = app.userInterface
        document = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        add_user_parameters(design)
        design.designType = adsk.fusion.DesignTypes.DirectDesignType

        manager = adsk.fusion.TemporaryBRepManager.get()
        body_occurrence, body_component = add_component(root, "PRINT - Main Body")
        lid_occurrence, lid_component = add_component(
            root, "PRINT - Vented Lid", (0.0, 0.0, BODY_HEIGHT)
        )
        drawer_occurrence, drawer_component = add_component(
            root, "PRINT - Battery Drawer", (7.0, 6.6, 2.7)
        )

        body = build_body(manager, body_component)
        lid = build_lid(manager, lid_component)
        drawer = build_drawer(manager, drawer_component)
        build_reference_parts(manager, root)

        design.exportManager.execute(
            design.exportManager.createFusionArchiveExportOptions(
                os.path.join(RESULTS_DIR, "DWM1001_Tripod_Enclosure.f3d")
            )
        )
        exported = []
        exported.extend(export_component(design.exportManager, body, "dwm1001_enclosure_body"))
        exported.extend(export_component(design.exportManager, lid, "dwm1001_enclosure_lid"))
        exported.extend(export_component(design.exportManager, drawer, "dwm1001_battery_drawer"))
        previews = save_previews(app, lid_occurrence, drawer_occurrence)

        log_path = os.path.join(RESULTS_DIR, "fusion_export_log.txt")
        with open(log_path, "w", encoding="utf-8") as log:
            log.write("DWM1001-DEV tripod enclosure generated successfully.\n")
            log.write(f"Fusion archive: {os.path.join(RESULTS_DIR, 'DWM1001_Tripod_Enclosure.f3d')}\n")
            for path in exported + previews:
                log.write(f"Created: {path}\n")

        ui.messageBox(
            "DWM1001 tripod enclosure created.\n\n"
            f"Fusion archive and print files are in:\n{RESULTS_DIR}"
        )
    except Exception:
        message = traceback.format_exc()
        try:
            os.makedirs(RESULTS_DIR, exist_ok=True)
            with open(
                os.path.join(RESULTS_DIR, "fusion_script_error.txt"),
                "w",
                encoding="utf-8",
            ) as error_log:
                error_log.write(message)
        finally:
            if ui:
                ui.messageBox(f"DWM1001 enclosure script failed:\n{message}")


def stop(_context: object) -> None:
    """Fusion script stop hook; no persistent event handlers are installed."""
