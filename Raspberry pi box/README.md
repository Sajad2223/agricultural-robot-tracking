# Pi 5 case — taller middle shell for the ZDE ZP511 M.2 HAT

Replacement **middle shell** for the CanaKit Turbine 3-piece Raspberry Pi 5
case. Taller than stock so the Pi 5 → ZP511 M.2 HAT → air gap → lid fan
stack fits. The stock **top** and stock **bottom** are reused unmodified.

## Files

| File | What it is |
|---|---|
| `PiCaseMiddle.py` | The parametric build script (master source) |
| `export/pi5_middle_shell.step` | CAD, for editing elsewhere |
| `export/pi5_middle_shell.3mf` | Send this to the slicer |
| `export/pi5_MiddleShell.stl` | The ring |
| `export/pi5_CouponBottom.stl` | Bottom-lip fit test — **print this first** |
| `export/pi5_CouponTop.stl` | Top-lip fit test — **print this first** |

Fusion design: `Pi5_Middle_Shell_M2HAT` (Default Project, Team hub).

## Editing it

The model is **script-parametric**, not Fusion-parametric: the numbers live
at the top of `PiCaseMiddle.py`, not in Fusion's parameter dialog. Edit the
values, save, and re-run — it wipes the old result and rebuilds in ~2 s.

Fusion → **Utilities → ADD-INS → Scripts and Add-Ins** (or `Shift+S`) →
`PiCaseMiddle` → Run.

The script lives at
`~/Library/Application Support/Autodesk/Autodesk Fusion 360/API/Scripts/PiCaseMiddle/`.
This copy is a reference; edit either and copy across.

## Current geometry

    Footprint      91.0 x 62.0 mm, 2.4 mm wall, 3.0 mm corner radius
    Height         34.0 mm   (stock 17.0 mm + 17.0 mm)

    Stack, measured from the shell's bottom face
      Pi PCB top surface       3.50
      HAT PCB underside       14.50   (11.0 mm standard GPIO stack)
      HAT + SSD + screw top   21.00
      Fan underside           26.00   (5.0 mm free air above the HAT)
      Shell top face          34.00

Port apertures sit at their stock height relative to the Pi PCB — the extra
height is added *above* them, so the ring is stretched upward and nothing
about the port positions changes.

Aperture positions come from Raspberry Pi drawing RP-008347-DS-1 and are
verified against the exported STL:

    usb_c      -Y wall   X  8.20.. 20.20   Z  3.00..10.00
    hdmi_0     -Y wall   X 23.30.. 34.30   Z  3.00..10.00
    hdmi_1     -Y wall   X 36.70.. 47.70   Z  3.00..10.00
    ethernet   +X wall   Y  4.70.. 21.70   Z  3.00..18.00
    usb_a_lo   +X wall   Y 24.60.. 39.60   Z  3.00..20.00
    usb_a_hi   +X wall   Y 42.50.. 57.50   Z  3.00..20.00

The two micro-HDMI ports are only 13.4 mm apart, so their openings are held
to 11.0 mm — that leaves a 2.4 mm web (one wall thickness) rather than an
unprintable sliver. The script prints every web width when it runs and
flags anything under 1.2 mm.

A full-size HAT is 56.5 mm wide — 0.5 mm wider than the Pi. The script
opens an internal relief pocket above the HAT line automatically; right now
that is 0.15 mm per side in Y.

## MEASUREMENT SHEET

Everything below is currently a **best-estimate default**. CanaKit does not
publish CAD or dimensioned drawings for this case, so these have to come off
your parts. Measure, edit the matching constant, re-run.

### A. Stock middle part — footprint

| # | Parameter | Now | How to measure |
|---|---|---|---|
| 1 | `OUTER_X` | 91.0 | Overall length, outside to outside |
| 2 | `OUTER_Y` | 62.0 | Overall width, outside to outside |
| 3 | `CORNER_R` | 3.0 | Outside corner radius (radius gauge, or trace and fit) |
| 4 | `WALL` | 2.4 | Wall thickness at mid-height, away from any lip |
| 5 | `STOCK_RING_HEIGHT` | 17.0 | Overall height of the stock middle part |

### B. Stock middle part — the two lips

For each end, first decide **which way the step goes**:

- wall relieved on the **inside** → an outer skirt that drops **over** a rim → `"inner_step"`
- wall relieved on the **outside** → an inner tongue that goes **into** a groove → `"outer_step"`
- no step at all, flat butt joint → `"none"`

| # | Parameter | Now | How to measure |
|---|---|---|---|
| 6 | `BOTTOM_LIP_MODE` | `inner_step` | Which way the bottom step goes |
| 7 | `BOTTOM_LIP_H` | 2.5 | Height of the stepped band |
| 8 | `BOTTOM_LIP_T` | 1.2 | Thickness of what's left in the lip |
| 9 | `TOP_LIP_MODE` | `outer_step` | Which way the top step goes |
| 10 | `TOP_LIP_H` | 2.5 | Height of the stepped band |
| 11 | `TOP_LIP_T` | 1.2 | Thickness of what's left in the lip |

### C. The stack — measure with everything assembled

| # | Parameter | Now | How to measure |
|---|---|---|---|
| 12 | `PCB_TOP_Z` | 3.5 | Pi in the tray, stock ring on. Depth-gauge from the ring's bottom face up to the Pi PCB **top** surface. Shortcut: measure to the bottom of the Ethernet cutout and add 0.5 |
| 13 | `HAT_PCB_ABOVE_PCB` | 11.0 | Pi PCB top → HAT PCB underside. This is your standoff height |
| 14 | `HAT_TOP_ABOVE_PCB` | 17.5 | Pi PCB top → **highest** point of HAT + SSD + retaining screw head |
| 15 | `FAN_DROP_BELOW_LID` | 8.0 | Lid upside down on the bench. Seating face → lowest point of the fan |
| 16 | `HAT_TO_FAN_GAP` | 5.0 | Design choice, not a measurement. Don't go below ~4 mm or the fan stalls against the HAT |

`RING_HEIGHT_OVERRIDE` forces a height and ignores 12–16.

## PRINTING

**Print the two coupons first.** They are ~3 g and about 10 minutes each.
`CouponBottom` should seat on the stock bottom tray; `CouponTop` should
accept the stock lid. If either is tight or sloppy, adjust the lip
parameters (or just `FIT_CLEARANCE`) and re-run — before committing to the
several-hour print of the full ring.

| Setting | Value |
|---|---|
| Orientation | Upright, bottom face on the bed — as exported |
| Supports | None needed |
| Layer height | 0.2 mm |
| Perimeters | 4 |
| Infill | 20% (there is almost no infill in a 2.4 mm wall) |
| Brim | 5 mm — it's a tall part with a small footprint |
| `FIT_CLEARANCE` | 0.25 mm PLA · 0.35 mm PETG/ABS · 0.15 mm resin |

Nothing needs support. The only overhangs are the tops of the port
apertures (bridges, 11–17 mm — fine in PLA) and a 1.2 mm inward ledge where
the bottom lip steps out. The top lip steps *inward* going up, so it does
not overhang at all.

**Material note.** PLA is fine with stick-on heatsinks and the lid fan, but
it softens around 55–60 °C and a closed case around a loaded Pi 5 can reach
45–50 °C internally. PETG has more margin if you plan to run it hard.

## Design decisions worth knowing

- **Sides are solid, deliberately.** The lid fan blows down; the stock tray
  has 50+ vent holes to exhaust through. Side vents in the upper band would
  short-circuit that path and let the fan recirculate its own air. If you
  want them anyway, set `SIDE_VENTS = True`.
- **No microSD notch.** You're booting from NVMe. `SD_SLOT = True` adds one,
  but verify the position against your board first — it is the one aperture
  not taken from the official drawing.
- **`CABLE_NOTCH`** cuts a notch in the top of the GPIO-side wall if you
  need a ribbon or jumper wires to exit without lifting the lid.
