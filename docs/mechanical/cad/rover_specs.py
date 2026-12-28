"""Shared parametric mechanical dimensions for the RTK Rover v2.3.2 enclosure.

Architecture (v2.3.2 - Symmetric Battery_Cradle_5000 Warren Truss & 3-Boss Bracing):
- v2.3.2: Symmetrized Battery_Cradle_5000 truss web into 3 zone-clipped regions:
  left column 100% mirror-symmetric around Y=92.0 (6-bay mirrored Warren zigzag
  between BL/TL, removed redundant Y=120.375 bar & extra corner diagonals),
  upper header 100% mirror-symmetric around X=+4.875 (pure 4-bay M-truss), and
  identical clean '+' cardinal bracing on all 3 M3 bosses (BL, TL, TR).
- v2.3.1: Fixed 4 structural/truss defects in Battery_Cradle_5000: braced
  battery support shelf (trussed pillar X=[-22.25,+4.00] + 5x5 mm knee gusset
  + short R1.0 stub to +12.00), unbroken vertical inner bulkhead X=[-24.25,-22.25]
  (Y=26..158) eliminating the floating strut above TL, aligned 4-bay/3-bay
  trusses eliminating the TL corner pinch, and solid wrapped inner mortise pier
  (X=[32.00, 39.75]) tied continuously into the pocket roof and TR boss.
- v2.3.0: Replaced Battery_Adapter_5000 with a dedicated 2-piece side-access
  5000 mAh housing (Battery_Cradle_5000 3-screw cradle + Battery_Door_5000
  1-screw interlocking right-side door sliding straight -Y 10.50 mm to unlock),
  shifting the 5000 mAh cell up +13.25 mm (Y = 52.50..118.50 mm) for a 19 mm
  inline JST-PH/XT30 connector & finger-pull bay over BAT_SLOT. Zero changes
  to Back_Chassis_Frame, Pole_Lid, Battery_Cradle (10000 mAh), or other parts.
- v2.2.7: Refactored the 6 separate Back_Chassis_Frame plunger blocks into one
  clean flush-sided hollow rectangular housing (X = 46.00..60.00 mm,
  Y = 20.00..52.00 mm) with continuous side walls tying the outer flange wall to
  the front centerline-split nose cradle (X = 46.00..47.75 mm), eliminating the
  solid 13.3 mm rail brick while preserving the exact 8.25 mm insertion bay.
- v2.2.6: Added integral centerline-split lower plunger U-cradle on
  Back_Chassis_Frame (X = 46.00..47.75 mm, Y = 23.80..48.20 mm, Z <= -8.62 mm)
  mirroring Plunger_Capture_Clip right behind the Waveshare domes so pressed
  plungers cannot tip downward away from the button domes.
- v2.2.5: Updated Power Board holes to 16.0 x 76.0 mm (2x2 mm edge inset per
  REF_power.stp), relocated tactile button-plunger capture from Top_Cover to a
  slide-in Back_Chassis_Frame Plunger_Capture_Clip (9th printable part),
  equispaced E220 SMA at X = +20.65 mm (20.30 mm pitch w/ UM982 SMAs), extended
  left-wall headphone pocket full height (1.50 mm Ground-pin solder clearance),
  added conical-base reinforced standoffs (Waveshare/UM982/E220/Power), and added
  2 x M2 Ruthex bosses at diagonal speaker corners (-45.20, 33.00) & (-21.20, 9.00).
- v2.2.4: Relocated the partial-height Headphone L-Tab and matching Top_Cover
  notch from the bottom wall to the left (-X) wall centered on the speaker's -X
  slot (HP_CY = SPK_CY = 21.00 mm), restoring a continuous bottom cover skirt.
- v2.2.3: Added downward (-Z_asm) anti-rotation D-flat to the GX-12 crown bore
  (matching REF_gx12.stp), slotted all 4 walls of the Speaker tower top-to-bottom
  (leaving 4 corner L-pillars), and added the REF-headphone-jack.stp pocket.
- v2.2.2: Eliminated teardrop crowns on Pole_Tilt_Wedge_37_5 SHCS holes (pure
  round Dia 6.80 / 11.40 mm) and skeletonized the side-profile extrusion into an
  open Warren-truss frame (54.12 cm^3, ~37% mass reduction, 100% support-free).
- v2.2.1: Rotated Pole_Tilt_Wedge_37_5 by 90 deg around the vertical 1/4"-20
  laser-mount stud so the 60 x 135 mm platform runs sideways (parallel to screen
  width) beside the pole clamp (REF-laser_pole_mount.stp), integrated the
  real mount into collision checks/assemblies/renders, and switched to unified
  side-profile extrusion printed side-down (100% support-free).
- v2.1.6: Added UM_CSK_RECESS = 1.60 mm rear counterbore at the 4 Holybro UM982 M2
  bores (9.20 mm effective span -> 2.80 mm engagement, 1.20 mm margin for M2x12 CSK).
  1. Back_Chassis_Frame: Flat back plate carrying ALL electronics standoffs/cradles
     (Waveshare 3.5B, underneath RTC Coin Cell holder at Y = 64.0, Holybro UM982,
     E220 LoRa, Power Board w/ 5.0 mm M2 Ruthex blind pockets, open-center Speaker
     pocket frame + ridge), full-width R6.0 Top L-Wall bulkhead w/ 50/50 split
     corner piers at Y = 173.2..180.0 (GX-12 centered, E220 SMA w/ downward D-flat,
     UM982 SMAs), Right Button-Plunger Flange + low rail, continuous Left/Bottom/Right
     4.5 mm inner cover-capture rim, 6 open-top full-height M3 cover bosses
     (Z = -2.65 mm), and relocated under-Waveshare BAT_SLOT (25.0, 35.5).
  2. Top_Cover: Clean lift-off shell with ZERO connectors/modules mounted on it;
     flush glass opening, USB-C tunnel, MicroSD slot + finger scoop, speaker
     acoustic grille slots, 4 x UM982 status LED light pipes + SWITCH pinhole,
     Option H1 U-groove, downward inverted-U comb capturing button plungers, and
     matching lower-half top-corner wrap (Y <= 173.0) for 6 symmetric M3 x 8/10 CSK.
  3. External Option B2 Pods (Shared 4 x M3 Grid & Aligned JST Slot):
     - 10000 mAh: Unified skeletonized Battery_Cradle (4-screw, integral
       Bottom-Left Capture Corner opposite Bottom-Right cable exit) + solid
       Pole_Lid (twin 1/4"-20 Ruthex inserts).
     - 5000 mAh: Dedicated 2-piece side-access Battery_Cradle_5000 (3-screw:
       TL/TR/BL) + Battery_Door_5000 (1-screw: BR, straight -Y 10.50 mm
       slide-out interlock with top tongue-in-mortise & bottom labyrinth step).
  4. Slim_Sun_Shield (Option H1): Ultra-thin 1.6 mm PETG tapered hood plugging into
     the recessed U-groove in Top_Cover (zero magnets, zero protruding side bosses).

Coordinate convention (looking at the front touchscreen in portrait, USB-C down):
  X: horizontal (+X = right, -X = left), centered at X = 0.0 on outer case
  Y: vertical   (+Y = top RF crown, -Y = bottom USB-C end), spans [0.0, CASE_H]
  Z: depth      (Z = 0.0 = outer Top_Cover faceplate / Waveshare glass front;
                 -Z goes backward toward Back_Chassis_Frame and rear Battery/Pole Pod)
"""

import os

__filename__ = os.path.basename(__file__)
__version__ = "v2.3.2"

# ==============================================================================
# Overall Main Electronics Body (PETG on Snapmaker 2.0, 100% Support-Free)
# ==============================================================================
CASE_W = 120.0          # X: [-60.0, +60.0]
CASE_H = 180.0          # Y: [0.0, 180.0]
CORNER_R = 6.0

WALL_SIDE = 3.0         # Outer side wall thickness (X_inner = +/-57.0)
WALL_BOT = 3.0          # Bottom wall thickness (Y_inner_bot = 3.0)
WALL_TOP = 3.0          # Top L-wall nominal thickness (Y_inner_top = 177.0)
WALL_FRONT = 2.4        # Top_Cover front faceplate thickness (Z = 0.0..-2.4)
WALL_BACK = 3.0         # Back_Chassis_Frame floor thickness (Z = -25.0..-28.0)

# Z Stack Planes (Z = 0.0 at front screen glass plane)
Z_FRONT_OUTER = 0.0
Z_FRONT_INNER = -WALL_FRONT             # -2.4
Z_PLATE_INNER = -25.0                   # 22.6 mm clear bay (clears 20.57 mm Power Board on 3 mm standoffs)
Z_PLATE_OUTER = Z_PLATE_INNER - WALL_BACK  # -28.0 (flat bed plane for Back_Chassis_Frame)

# Fit Clearances (PETG, 0.4 mm nozzle, 4 perimeters)
FIT_CLEAR = 0.25        # General module XY slip clearance per side
NOTCH_CLEAR = 0.20      # Top_Cover lap clearance around Back_Chassis_Frame L-wall & right flange
HOLE_CLEAR_M2 = 2.30    # M2 pass-through bore
HOLE_CLEAR_M3 = 3.40    # M3 pass-through bore

# Inner Perimeter Capture Rim on Back_Chassis_Frame (captures Top_Cover lip on Left, Bottom, Right)
RIM_CLEAR = FIT_CLEAR   # 0.25 mm PETG slip inside Top_Cover inner walls (X=+/-57.0, Y=3.0)
RIM_THK = 1.60          # 4 solid perimeters @ 0.4 mm nozzle (X=[+/-55.15, +/-56.75], Y=[3.25, 4.85])
RIM_H = 4.50            # Z = -25.0..-20.5 mm (4.35 mm engagement overlap inside Top_Cover Z=-24.85)

# Ruthex Heat-Set Insert Specs (user-supplied)
RUTHEX_M2_OD = 3.2
RUTHEX_M2_DEPTH = 5.0
RUTHEX_M2_MIN_WALL = 1.3
RUTHEX_M2_BOSS_OD = 6.2     # >= 3.2 + 2*1.3 = 5.8

RUTHEX_M3_OD = 4.0
RUTHEX_M3_DEPTH = 6.7
RUTHEX_M3_MIN_WALL = 1.6
RUTHEX_M3_BOSS_OD = 7.8     # >= 4.0 + 2*1.6 = 7.2

RUTHEX_Q20_OD = 8.0
RUTHEX_Q20_DEPTH = 13.7
RUTHEX_Q20_MIN_WALL = 3.3
RUTHEX_Q20_BOSS_OD = 15.2   # >= 8.0 + 2*3.3 = 14.6

# ==============================================================================
# 1. Waveshare ESP32-S3-Touch-LCD-3.5B (from REF-Waveshare-ESP32-S3-Touch-LCD-3.5B.stp + header)
# ==============================================================================
# Normalized REF glass front sits at Z = 0.0; datum is center of 61.00 x 92.44 glass.
WS_GLASS_W = 61.00
WS_GLASS_H = 92.44
WS_GLASS_R = 6.00           # Exact Waveshare R6.00 corners matching fixed REF-Waveshare...stp
WS_PCB_W = 54.50
WS_PCB_H = 78.00
WS_STANDOFF_DX = 48.50      # 4 x M2.0 female brass pillars ending at Z = -11.50
WS_STANDOFF_DY = 72.00
WS_STANDOFF_Z_END = -11.50
WS_STANDOFF_OD = 6.0        # Reinforced upper shaft OD (top 3.0 mm straight)
WS_STANDOFF_BASE_OD = 9.6   # Flared conical base OD at Back Plate Z = -25.00
WS_STANDOFF_CONE_H = 10.5   # Tapered cone height (top 3.0 mm kept at WS_STANDOFF_OD)

WS_CX = 18.50               # Glass X: [-12.00, +49.00]
WS_CY = 52.50               # Glass Y: [+6.28, +98.72]

# Measured feature coordinates relative to glass center (0, 0) & front Z = 0.0:
# USB-C (bottom edge)
WS_USBC_W = 13.5
WS_USBC_Z_CTR = -8.72
WS_USBC_H_OPEN = 8.4

# Tactile buttons PWR, RESET, BOOT (Solid[0,1,2] exact centroids relative to glass)
# relY = [-25.00, -16.50, -8.00], Z_rel = -8.62, outer contact dome X_rel = +26.85
WS_BTN_X_DOME = WS_CX + 26.85           # +45.35
WS_BTN_Y_LIST = [WS_CY - 25.00, WS_CY - 16.50, WS_CY - 8.00]  # [27.50, 36.00, 44.50]
WS_BTN_Z_CTR = -8.62

# MicroSD card slot (Solid[3] metal shroud relY = [+17.80, +31.80], relX_max = +30.35 -> +48.85)
WS_SD_Y0 = WS_CY + 16.80                # 69.30
WS_SD_Y1 = WS_CY + 32.80                # 85.30
WS_SD_Z_CTR = -8.25

# Integrated Unified Hollow Plunger Housing + Slide-In Plunger_Capture_Clip (Back_Chassis_Frame)
FLANGE_Y0 = 20.0                        # Clears Bottom-Right M3 boss (54.2, 6.8) with 2.0 mm below housing
FLANGE_Y1 = 52.0                        # Housing spans [20.0, 52.0]; MicroSD slot on Top_Cover right wall
PLUNGER_BLK_X0 = 56.00                  # Inner step wall (56..57) giving uniform 4.00 mm bearing wall (56..60)
PLUNGER_BLK_X1 = 57.00
PLUNGER_BLK_Z_TOP = -4.2                # Clears Glass (-1.10) & Top_Cover front (-2.4) safely
PLUNGER_U_X0 = 49.90                    # Slide-in Plunger_Capture_Clip inner face (clears glass 49.25 by 0.65)
PLUNGER_U_X1 = 51.60                    # 1.70 mm thick clip (1.55 mm travel to collar +53.15)
PLUNGER_NOSE_DIA = 3.20
PLUNGER_U_SLOT_W = 3.70                 # 0.25 mm radial slip clearance around Dia 3.20 mm nose
PLUNGER_CLIP_CLEAR = 0.12               # Snug per-side slide clearance in vertical side-wall tracks
PLUNGER_CLIP_Y0 = 21.55                 # 28.90 mm tall clip (2.25 mm engagement inside both side-wall slots)
PLUNGER_CLIP_Y1 = 50.45
PLUNGER_CLIP_Z_BOT = -11.55             # 0.15 mm clear above PLUNGER_SLOT_Z_BOT (-11.70)
PLUNGER_CLIP_Z_TOP = PLUNGER_BLK_Z_TOP  # -4.20 (0.80 mm clear below Top_Cover sun-shield rib -3.40)
PLUNGER_TRACK_BOT_Y1 = 23.80            # Bot side wall Y=[20.0, 23.8] (0.80 mm clear below PWR collar 24.6)
PLUNGER_TRACK_TOP_Y0 = 48.20            # Top side wall Y=[48.2, 52.0] (0.80 mm clear above BOOT collar 47.4)
PLUNGER_TRACK_END_WALL = 1.40           # Closed outer end wall in Y (slots open to Y=21.40 & Y=50.60)
PLUNGER_SLOT_Z_BOT = -11.70             # Slot stop-floor Z inside side-wall clip tracks (0.15 mm below clip)
PLUNGER_CRADLE_X0 = 46.00               # 0.65 mm clear of WS_BTN_X_DOME (+45.35); anti-tip nose cradle
PLUNGER_CRADLE_X1 = 47.75               # 1.75 mm axial bearing; clears 8.25 mm min insertion bay (47.75..56.00)
PLUNGER_CRADLE_Y0 = PLUNGER_TRACK_BOT_Y1  # 23.80 (2.50 mm clear of bottom-right Waveshare cone)
PLUNGER_CRADLE_Y1 = PLUNGER_TRACK_TOP_Y0  # 48.20 (fits cleanly between unified side walls)
PLUNGER_CRADLE_Z_TOP = WS_BTN_Z_CTR     # -8.62 (lower half-mirror split along plunger centerline)

# ==============================================================================
# 2. RTC Coin Cell + Holder (Underneath Waveshare! From REF-coin-cell*.stp)
# ==============================================================================
RTC_CX = 18.50              # Centered cleanly under Waveshare PCB & between standoffs
RTC_CY = 64.00              # Wires exit -Y (toward Y~46.4, Z=-25..-21); clears relocated BAT_SLOT Y_max=40.0 by 6.4 mm & top WS standoffs by 8.6 mm

# ==============================================================================
# 3. Power Board (from REF_power.stp: 20.0 x 80.0 x 20.57H mm, 2x2 mm holes)
# ==============================================================================
PB_W = 20.0
PB_H = 80.0
PB_HOLE_DX = 16.0           # 2.0 mm inset from +-X edges (X = -47.0, -31.0)
PB_HOLE_DY = 76.0           # 2.0 mm inset from +-Y edges (Y = 53.0, 129.0)
PB_CX = -39.00              # X: [-49.00, -29.00]; 1.5 mm clear of Mid-Left M3 (-50.5) & 21.73 mm clear of right-facing Header (-7.27)
PB_CY = 91.00               # Y: [51.00, 131.00]; 5.1 mm above Bot-Left Pod M3 (45.9), 7.1 mm below Top-Left Pod M3 (138.1)
PB_STANDOFF_H = 2.55        # +0.55 mm clear of -2.00 mm trace protrusion, full 5.00 mm Ruthex M2 pocket; peak -3.88 mm (1.48 mm below cover)
PB_STANDOFF_BASE_OD = 8.2   # Lower root flare OD (top 1.55 mm kept at RUTHEX_M2_BOSS_OD 6.2)
PB_STANDOFF_CONE_H = 1.00   # Tapered cone height (45-deg root reinforcement)

# ==============================================================================
# 4. Speaker (from REF-speaker.stp: 28.0 x 30.0 x 10.0H mm, Flat on Back Plate)
# ==============================================================================
# Normalized with +Z cone upward and 2 mm wire bump at +Y: body [-14, +14] x [-14, +14], bump [+14, +16]
SPK_W = 28.0
SPK_H = 28.0
SPK_Z_THK = 10.0
SPK_CX = -33.20             # Body X: [-47.20, -19.20]; 2.8+ mm clear of Bot-Left M3 (-50.3) & 10.13 mm clear of right-facing Header (-7.27)
SPK_CY = 21.00              # Body Y: [7.00, 35.00], wire bump Y=[35.0, 37.0]; clears Bot-Left Pod M3 (38.1) by 1.1 mm
SPK_PEDESTAL_H = 11.5       # Seating ridge at Z = -13.50 -> speaker front cone at Z = -3.50 (1.1 mm behind Top_Cover)
SPK_WALL = 1.6              # 4-perimeter pocket wall (31.6 x 31.6 outer)
SPK_RIDGE_W = 2.0           # Continuous inner seating ledge width (24.4 x 24.4 open acoustic chamber)
SPK_SLOT_W = 15.0           # Top-to-bottom open slot on all 4 sides (leaves 8.3 mm corner L-pillars; clears 12 mm headphone jack & +Y speaker wires)
SPK_M2_POINTS = [(-45.20, 33.00), (-21.20, 9.00)]  # Diagonal M2 mounting ears on REF-speaker.stp; bosses flush at Z=-13.50

# ==============================================================================
# 4b. 3.5mm Panel-Mount Headphone Jack (from REF-headphone-jack.stp, Left Wall)
# ==============================================================================
# Body: 12.00 x 14.00 x 6.30H mm + 3.00 mm solder pins (total H = 9.30 mm) + Dia 5.90 x 3.50L M6 bushing.
HP_BODY_W = 12.00           # Rectangular housing width (Y when side-mounted)
HP_BODY_L = 14.00           # Rectangular housing length (X when side-mounted)
HP_BODY_H = 6.30            # Rectangular housing thickness (Z)
HP_PIN_DROP = 3.00          # 5 solder lugs protruding +Z toward speaker cavity (total H = 9.30 mm)
HP_BUSHING_DIA = 5.90       # M6 x 0.5 threaded panel bushing OD
HP_BUSHING_L = 3.50         # Threaded bushing protrusion beyond front of jack body
HP_CY = SPK_CY              # 21.00 (aligned dead-center with speaker tower -X slot Y=[13.50, 28.50])
HP_Z_CTR = -21.50           # Body Z=[-24.65, -18.35], pins +Z=[-18.35, -15.35] (1.85 mm clear below speaker -13.50)
HP_BORE_DIA = 6.20          # Pure round M6 bushing pass-through (+0.30 mm PETG clearance)
HP_WALL = 1.50              # Outer bulkhead web X=[-60.0, -58.50] (exposes 2.00 mm M6 thread outside X=-60.0 for Dia 8 mm knurled nut)
HP_RECESS_W = HP_BODY_W + 2.0 * FIT_CLEAR   # 12.50 mm inner anti-rotation key pocket (cuts straight up to HP_TAB_Z_TOP=-13.50 for 1.50 mm Ground-pin solder clearance)
HP_RECESS_H = HP_BODY_H + 2.0 * FIT_CLEAR   # 6.80 mm body height reference (pocket opens full height -25.00..-13.50)
HP_TAB_W = 18.5             # Left L-Tab outer Y span Y=[11.75, 30.25] (3.00 mm side piers; 1.75 mm clear of Bot-Left M3 relief Y=9.80)
HP_TAB_Z_TOP = -13.50       # Partial-height Left L-Tab top (Z=-28.0..-13.50; Top_Cover keeps 13.3 mm front left skirt)

# ==============================================================================
# 5. Holybro UM982 (from REF-holybro-um982.stp: 34.8 x 58.9 x 14.4H mm)
# ==============================================================================
UM_W = 34.80
UM_BODY_H = 53.20
UM_TOTAL_H = 58.90          # Includes 5.7 mm SMA protrusion
UM_Z_THK = 14.40
UM_SMA_PITCH = 20.30
UM_SMA_EDGE_X = 7.25        # Relative to UM left edge
UM_SMA_Z_FROM_BACK = 5.95   # Measured Z=5.95 from back Z=0.0 (= 8.45 from front Z=14.40)

UM_CX = -9.80               # X: [-27.20, +7.60]; center Faraday barrier (1.80 mm right of PB -29.0, 1.40 mm left of E220 +9.0)
UM_LEFT_X = UM_CX - UM_W / 2.0          # -27.20
UM_TOP_Y = 178.00           # Body Y: [124.80, 178.00]; 2.0 mm local roof web (178.0..180.0); 26.08 mm clear above LCD
UM_BOT_Y = UM_TOP_Y - UM_BODY_H         # +124.80
UM_CY = 0.5 * (UM_BOT_Y + UM_TOP_Y)     # +151.40
UM_BACK_Z = -17.20          # Standoffs = 7.80 mm off Back Plate Z=-25.0 (4-M2 rear CSK screws)
UM_FRONT_Z = UM_BACK_Z + UM_Z_THK       # -2.80 (0.40 mm behind Top_Cover inside Z=-2.40)
UM_SMA_Z = UM_BACK_Z + UM_SMA_Z_FROM_BACK  # -11.25

UM_SMA_SLAVE_X = UM_LEFT_X + UM_SMA_EDGE_X              # -19.95
UM_SMA_MASTER_X = UM_SMA_SLAVE_X + UM_SMA_PITCH         # +0.35
UM_SMA_ACCESS_DIA = 10.5

# UM982 rear 4-M2 hole positions & front LED / SWITCH exact offsets from REF-holybro-um982.stp
UM_M2_X_OFFS = [2.85, 31.95]
UM_M2_Y_OFFS = [5.80, 46.30]
UM_LED_Y = UM_BOT_Y + 30.20             # 155.00
UM_LED_X_LIST = [UM_LEFT_X + dx for dx in (9.90, 14.90, 19.90, 24.90)]  # [-17.30, -12.30, -7.30, -2.30]
UM_SW_X = UM_LEFT_X + 24.90             # -2.30
UM_SW_Y = UM_BOT_Y + 13.31              # 138.11
UM_CSK_RECESS = 1.60                    # Rear counterbore depth (9.20 mm effective span -> 2.80 mm engagement, 1.20 mm margin for M2 x 12 mm CSK)
UM_STANDOFF_OD = 5.4                    # Upper shaft OD (top 2.8 mm straight)
UM_STANDOFF_BASE_OD = 9.0               # Conical base OD at Back Plate Z = -25.00 (1.00 mm clear of Power Board)
UM_STANDOFF_CONE_H = 5.0                # Tapered cone height (top 2.8 mm kept at UM_STANDOFF_OD)

# ==============================================================================
# 6. E220 LoRa Module (from REF-e220-module.stp: 40.0 x 60.0 x 16.0H mm)
# ==============================================================================
E220_W = 40.0
E220_H = 60.0
E220_HOLE_DX = 35.0
E220_HOLE_DY = 55.0
E220_CX = 29.00             # X: [+9.00, +49.00]; 38.0 mm clear of Power Board (-29.0), 1.4 mm right of UM982 (+7.6), 1.2 mm clear of Mid-Right M3 (+50.2)
E220_CY = 134.00            # Y: [104.00, 164.00]; 5.28 mm above glass, 1.4+ mm clear below LoRa SMA tail (165.4)
E220_STANDOFF_H = 8.50      # Underside trace (-3.0 mm) at Z=-19.50 (+0.50 mm clear above Top-Right POD M3 -20.0); top at -3.50 (1.10 mm below cover)
E220_STANDOFF_BASE_OD = 9.2 # Conical base OD at Back Plate Z = -25.00 (0.80 mm clear of UM982)
E220_STANDOFF_CONE_H = 5.0  # Tapered cone height (top 3.5 mm kept at RUTHEX_M2_BOSS_OD 6.2; 0.50 mm below -3.0 mm underside keepout)

# ==============================================================================
# 7. Bulkhead Connectors on Back_Chassis_Frame Top L-Wall
# ==============================================================================
TOP_CORNER_SPLIT_Y = 173.2  # 50/50 split plane through top-corner M3 bosses (+-54.2, 173.2); Back wraps Y=173.2..180, Top_Cover wraps Y<=173.0
TOP_CORNER_WRAP_X_IN = 50.6 # Inner X edge of upper corner piers (0.30 mm inside Dia 7.8 boss for clean non-tangent union; 1.60 mm clear of E220, 2.35 mm clear of GX-12 relief)

# LoRa Female SMA Pigtail (from REF-sma-female-lora-connector.stp, downward -Z_asm anti-rotation D-flat)
E220_SMA_X = UM_SMA_MASTER_X + UM_SMA_PITCH  # +20.65 (equispaced 20.30 mm pitch w/ UM982 Slave -19.95 & Master +0.35; 2.24 mm clear of REF_e220)
E220_SMA_Z = UM_SMA_Z       # -11.25
E220_SMA_DIA = 6.6
E220_SMA_FLAT = 5.98        # Across-flat height from +Z crown to -Z flat (flat at Z=-13.930, 0.125 mm clear of -13.805)
E220_SMA_WALL = 2.6         # Inner flange face at Y = 177.40

# GX-12 5-Pin Compass Bulkhead (from REF_gx12.stp, Z-centered in main body w/ downward -Z_asm D-flat)
GX12_X = -39.50             # Flange [-47.25, -31.75]; clears Top-Left M3 (-54.2) & UM982 (-27.2)
GX12_Z = -14.00             # Exact center of 28.0 mm main chassis Z = [0.00, -28.00]
GX12_HOLE_DIA = 12.2        # M12 x 0.75 barrel clearance
GX12_FLAT = 11.25           # Downward (-Z_asm) anti-rotation D-flat across-flat height (Z_flat=-19.15, 0.15 mm clear of REF_gx12 -19.000)
GX12_NUT_RECESS_DIA = 17.5
GX12_WALL = 2.6             # Inner wall Y = 177.40 -> outer Y = 180.00

# ==============================================================================
# 8. Cover Closure (6 x Symmetric Front-Entry M3) & Option B2 Rear Pod Mount (4 x M3)
# ==============================================================================
COVER_M3_POINTS = [
    (-54.2,   6.8),         # Bottom-Left corner (leaves >= 1.75 mm side & 1.13 mm R6 corner wall)
    ( 54.2,   6.8),         # Bottom-Right corner
    (-54.1, 108.0),         # Mid-Left edge (1.85 mm outside wall; 1.2 mm clear of PB X=-49)
    ( 54.1, 108.0),         # Mid-Right edge (above Right Flange Y=52, above MicroSD Y=85.3, below UM982 Y=124.8)
    (-54.2, 173.2),         # Top-Left corner (50/50 split wrap: Back_Chassis_Frame wraps +Y upper half, Top_Cover wraps -Y lower half)
    ( 54.2, 173.2),         # Top-Right corner (50/50 split wrap: Back_Chassis_Frame wraps +Y upper half, Top_Cover wraps -Y lower half)
]
COVER_BOSS_Z_TOP = -2.65    # Full-height boss (0.25 mm clamping gap below Z_FRONT_INNER=-2.40; flush w/ Top L-Wall)

# Shared Option B2 External Battery & Pole Pod Anchor Pattern (Ruthex M3 in Back Plate)
POD_CX = 2.0                # Centered over main electronics spine
POD_CY = 92.0
POD_M3_DX = 80.0            # X = -38.0 and +42.0 (80 mm horizontal pitch)
POD_M3_DY = 100.0           # Y =  42.0 and 142.0 (100 mm vertical pitch)
POD_M3_POINTS = [
    (POD_CX - POD_M3_DX / 2.0, POD_CY - POD_M3_DY / 2.0),  # (-38.0,  42.0)
    (POD_CX + POD_M3_DX / 2.0, POD_CY - POD_M3_DY / 2.0),  # (+42.0,  42.0)
    (POD_CX - POD_M3_DX / 2.0, POD_CY + POD_M3_DY / 2.0),  # (-38.0, 142.0)
    (POD_CX + POD_M3_DX / 2.0, POD_CY + POD_M3_DY / 2.0),  # (+42.0, 142.0)
]

# Battery JST-PH Pass-Through Slot in Back Plate (under Waveshare, aligned with bottom-right clear bay pocket)
BAT_SLOT_CX = 25.0          # X: [18.5, 31.5]; under Waveshare, clears R2.5 bay fillet (31.75) & POD M3 (38.10)
BAT_SLOT_CY = 35.5          # Y: [31.0, 40.0]; flush w/ bay bottom (31.0), 8.25 mm open below cell body (39.25)
BAT_SLOT_W = 13.0
BAT_SLOT_H = 9.0

# Standardized Option B2 Pod (10000 mAh Footprint + Capture Corner + Removable 5000 mAh Adapter)
POD_OUTER_W = 92.0          # X: [-44.0, +48.0] (6.0 mm corner margin outside X=-38/+42)
POD_OUTER_R = 5.5
POD_WALL = 2.4
POD_FRAME_WALL = 2.0        # 5 perimeters @ 0.4 mm nozzle for outer perimeter & inner LiPo pocket
POD_WEB_THK = 1.8           # 4-5 solid perimeters for interlocking Warren-truss web struts
POD_M3_SLEEVE_OD = 8.6      # Reinforced M3 corner sleeve around Dia 3.4 mm bolt bore
POD_FLOOR_THK = 3.0         # Lid base floor thickness (solid protection over rear truss)
POD_SPINE_W = 24.0
POD_SPINE_H = 16.2          # >= 13.7 mm 1/4"-20 insert + 2.5 mm solid closed safety floor
POLE_Q20_DY = 38.1          # 1.500" vertical pitch

POD_BAY_W = 64.5            # X: [-30.25, +34.25] (side walls out to -32.65/+36.65 -> clears M3 -38/+42)
POD_BAY_H = 124.0           # Y: [31.0, 155.0] (+8.25 mm bottom wire bend/exit space below cell Y=39.25)
POD_BAY_D = 12.8            # +1.8 mm wire-routing & foam/swelling allowance (Z = -28.0..-40.8)
POD_H = 132.0               # Y: [26.0, 158.0] (10 mm flange ears at Y=42 & 142 hold POD_M3_POINTS)

# Integral Bottom-Left Battery Capture Corner (opposite side from Bottom-Right cable exit)
POD_CAPTURE_X1 = -12.0      # Solid block X=[-30.25, -12.0], Y=[31.0, 38.75] behind Speaker; leaves bottom-right X=[-12.0, +34.25] open for JST leads
POD_CAPTURE_Y1 = 38.75      # Stops both cells cleanly at Y=39.25

# Battery Cell Reference Dimensions (Meshnology 1S LiPo pouches, bottom-right cable exit)
BAT5_CELL_W = 55.0          # Placed X=[-21.50, +33.50], body Y=[39.25, 105.25], wire tab X=[28.50, 30.50] Y=[37.25, 39.25]
BAT5_CELL_H = 68.0
BAT5_CELL_T = 10.0
BAT10_CELL_W = 63.0         # Placed X=[-29.50, +33.50], body Y=[39.25, 154.25]
BAT10_CELL_H = 115.0
BAT10_CELL_T = 11.0

# Dedicated 2-Piece Side-Access 5000 mAh Pod (replaces Battery_Adapter_5000)
# Battery_Cradle_5000 (3-screw: TL/TR/BL) + Battery_Door_5000 (1-screw: BR, -Y slide-out)
BAT5_CELL_Y0 = 52.50        # Cell body Y=[52.50, 118.50], wire tab Y=[50.50, 52.50], X=[-21.50, +33.50]
BAT5_POCKET_X0 = -22.25     # -0.75 mm slip left of 5000 mAh left edge (-21.50)
BAT5_DOOR_X_IN = 34.25      # +0.75 mm right of cell (+33.50); matches POD_CX + POD_BAY_W/2
BAT5_POCKET_Y0 = 52.00      # -0.50 mm below cell body (52.50); leaves 19 mm inline connector bay
BAT5_POCKET_Y1 = 119.25     # +0.75 mm above cell body (118.50)
BAT5_SHELF_T = 2.50         # Bottom support shelf thickness (Y=[49.50, 52.00])
BAT5_SHELF_PILLAR_X1 = 4.00 # Braced trussed support block X=[-22.25, +4.00], Y=[31.00, 52.00] (14.5 mm clear of BAT_SLOT)
BAT5_SHELF_X1 = 12.00       # Short 8.0 mm stub past pillar w/ 5x5 mm knee gusset & R1.0 tip (22.25 mm open for JST/finger pull)
BAT5_DOOR_Z_CLEAR = 0.15    # Per-side Z clearance -> door thick=12.50 mm (Z=[-40.65, -28.15]) vs cradle 12.80 mm
BAT5_DOOR_XY_CLEAR = 0.25   # Uniform PETG slip clearance across all mating seams
BAT5_DOOR_TOP_Y = 121.25    # Door main body top; cradle upper block starts at 121.50
BAT5_TONGUE_X0 = 40.00      # 5.15 mm interlocking tongue; mortise X=[39.75, 45.40]
BAT5_TONGUE_X1 = 45.15      # Leaves 2.60 mm outer capture wall [45.40, 48.00] & 5.75 mm inner pier [34.00, 39.75]
BAT5_TONGUE_Y1 = 131.75     # 10.50 mm engagement; mortise roof at 132.25 (5.45 mm solid PETG below TR boss)
BAT5_BOT_STEP_X = 31.50     # Cradle bottom rail steps back to X=31.50 for Y<=28.50
BAT5_BOT_STEP_Y = 28.50     # Door bottom foot Y=[26.00, 28.25] tucks under to X=31.75 (straight -Y slide-out)
BAT5_DOOR_GRIP_DEPTH = 0.80 # Recessed outer finger-grip grooves on +X=+48.00 face
BAT5_DOOR_OUTER_WALL = 2.40 # Keeps >= 1.60 mm (4 perimeters) behind recessed grip grooves

# ==============================================================================
# 9. Option H1 Slim Slot-In Sun Shield (Zero Magnets, Zero Protruding Bosses)
# ==============================================================================
# Continuous 1.90 mm wide x 1.80 mm deep U-groove in Top_Cover faceplate around LCD
SHIELD_U_X_LEFT = -15.40    # 3.40 mm clear of glass (-12.00)
SHIELD_U_X_RIGHT = 52.20    # 3.20 mm clear of glass (+49.00), 4.8 mm inside right outer wall (+60.0)
SHIELD_U_Y_BOT = 14.00      # Stops clear above Bot M3 (6.6)
SHIELD_U_Y_TOP = 102.00     # 3.28 mm clear above glass (98.72), clears Mid M3 (108.0) & LEDs (155.0)
SHIELD_GROOVE_W = 1.90
SHIELD_GROOVE_D = 1.80
SHIELD_WALL_T = 1.60        # 4 perimeters x 0.4 mm nozzle (nominal 0.15 mm clearance each side in groove)
SHIELD_DEPTH_TOP = 28.0     # Forward projection (+Z) above faceplate at top visor roof
SHIELD_DEPTH_BOT = 12.0     # Tapered side-cheek forward projection at bottom (open bottom for thumb access)

# ==============================================================================
# 10. 37.5-deg Laser-Mount Pole Tilt Wedge (Pole_Tilt_Wedge_37_5)
# ==============================================================================
# Local frame (X_w, V_w, U_w) has origin on top flat of laser shelf at the
# 1/4"-20 stud center: +U_w = front-to-back across 60 mm shelf (toward user),
# +V_w = vertically UP, +X_w = along 135 mm shelf length (right on Rover screen).
WEDGE_TILT_DEG = 37.5       # Display tipped 37.5 deg back from vertical (52.5 deg screen elevation)
WEDGE_DU_SB = 14.0          # Spine bottom (Y=55.0, Z=-60.20) offset forward (+U_w) of base 1/4"-20 bore
WEDGE_V_SB = 21.0           # Spine bottom elevation (+V_w) above shelf flat (unbroken rear skirt + USB-C)
WEDGE_MATE_GAP = 0.10       # Non-coplanar gap behind z_spine_back (-60.10 -> -60.20)

WEDGE_SPINE_WEB = 8.0       # Solid slanted wall under SHCS heads (5/8" -> 7.9 mm, 3/4" -> 11.1 mm eng)
WEDGE_POCKET_D = 2.5        # Spine alignment pocket depth (clears Pod back face Z=-43.9 by 13.7 mm)
WEDGE_POCKET_WALL = 3.0     # Pocket rim wall around 24.5 x 74.5 mm Pole_Lid spine
WEDGE_CORE_W = 32.0         # Side-extruded open-truss wedge width (X_w=[-16, +16], 45-deg pocket funnel)

WEDGE_SHELF_W = 60.0        # Laser mount flat platform width (Y_ref=[-30, +30] in REF model)
WEDGE_SHELF_L = 135.0       # Laser mount flat length (X_ref=[11.05, 146.05] in REF model)
WEDGE_SHELF_THK = 10.0      # Minimum outer shelf thickness (Z_ref=[64.22, 74.22])
WEDGE_RACK_H = 89.0         # Vertical clamp/rack tower height above shelf flat (Z_ref=74.22..163.22)
WEDGE_REF_Z_SHELF = 74.22   # Top flat Z in REF-laser_pole_mount.stp
WEDGE_REF_SLOT_OUTER = 24.80  # Outer 1/4"-20 slot end X_ref in REF-laser_pole_mount.stp (179.25 from pole)
WEDGE_REF_SLOT_INNER = 78.30  # Inner 1/4"-20 slot end X_ref in REF-laser_pole_mount.stp (125.75 from pole)
WEDGE_REF_POLE_X = 204.05   # Survey pole centerline X_ref in REF-laser_pole_mount.stp

WEDGE_SADDLE_CLR = 0.25     # Per-side slip fit over 60.0 mm shelf (60.50 mm front-to-back saddle span)
WEDGE_SKIRT_T = 3.2         # Front/rear anti-rotation skirt thickness (8 perimeters @ 0.4 mm)
WEDGE_SKIRT_DROP = 6.0      # Front/rear skirt drop below shelf flat (inside 10.0 mm min shelf)
WEDGE_FRONT_GUSSET_V = 5.5  # Front toe elevation above shelf flat at U = +(30.25 + 3.2)

WEDGE_CHORD_T = 4.5         # Open-truss outer perimeter chord thickness (floor, rear, front brace)
WEDGE_BOSS_HALF_U = 8.0     # Base 1/4"-20 Ruthex boss half-width along U_w (Dia 16 mm equiv -> >= 4 mm wall)
WEDGE_BOSS_V_REAR = 16.0    # Base boss rear top elevation (+V_w), >= 2.82 mm clear of Q20_Bot tunnel
WEDGE_BOSS_V_FRONT = 16.5   # Base boss front top elevation (+V_w), fuses directly into slanted spine beam
WEDGE_MID_STRUT_T = 4.5     # Central Warren-truss diagonal strut thickness (clear of both SHCS tunnels)
WEDGE_TIE_STRUT_T = 4.0     # Lower-rear & front-nose bracing strut thickness

WEDGE_Q20_CLR = 6.80        # 1/4"-20 SHCS shank pass-through bore (pure round)
WEDGE_Q20_SHCS_CBORE = 11.40  # 1/4"-20 SHCS head (9.53 mm) + 3/16" hex-key access hole (pure round)
