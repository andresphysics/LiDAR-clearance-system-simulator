# config.py - every tunable number lives here, with units.

# --- Window ---
WINDOW_WIDTH_PX = 1200          # pixels
WINDOW_HEIGHT_PX = 700          # pixels
FPS = 60                        # frames per second
BANNER_HEIGHT_PX = 80           # pixels, strip at top reserved for driver banner

# --- World scale ---
PIXELS_PER_METRE = 50           # pixels per metre (drawing scale only)

# --- Train (top view) ---
TRAIN_LENGTH_M = 12.0           # metres, simulated section of train
TRAIN_WIDTH_M = 3.0             # metres
NUM_SEGMENTS = 3                # count, equal-length segments (one LiDAR each per side)

# --- Clearance zones, ordered from the train outward ---
# (name, width in metres, RGB colour)
ZONES = [
    ("Foreign", 1.0, (200, 50, 50)),     # metres, red
    ("Caution", 1.0, (230, 170, 40)),    # metres, amber
    ("Safe",    1.5, (60, 160, 90)),     # metres, green
]

# --- Colours (RGB) ---
BACKGROUND_COLOR = (25, 28, 35)
TRAIN_COLOR = (150, 155, 165)
TEXT_COLOR = (235, 235, 235)

# --- LiDAR units ---
LIDAR_FAN_HALF_ANGLE_DEG = 80.0   # degrees, each side of the perpendicular
LIDAR_ANGLE_STEP_DEG = 0.5        # degrees between neighbouring rays
LIDAR_MAX_RANGE_M = 7.0           # metres
LIDAR_MARKER_SIZE_PX = 12         # pixels, side length of the square marker

# --- Detection pipeline (Phase 5A) ---
DETECTION_SCAN_HZ = 10.0          # scans per second, all six units scan together
RANGE_NOISE_SIGMA_M = 0.02        # metres, Gaussian noise added to the range of every return
NOISE_SEED = None                 # None = different noise every run; an integer = repeatable run
CLUSTER_RADIUS_M = 0.3            # metres, points closer than this join the same cluster
MIN_CLUSTER_POINTS = 4            # points, smaller clusters are rejected as noise
TRACK_MATCH_RADIUS_M = 0.4        # metres, max centroid move between scans to be the same cluster
PERSISTENCE_SCANS = 3             # consecutive scans before a cluster counts toward the banner
CLEAR_AFTER_SCANS = 3             # consecutive scans with no Foreign cluster before STOP NOW clears
STOP_ZONE_NAME = "Foreign"        # zone whose confirmed cluster latches STOP NOW
SETTLE_SCANS = 10                 # scans after a scenario loads before the terminal reports pass/fail

# --- Body sizes (used by scenario presets and by the P/B/O/N keys) ---
PASSENGER_RADIUS_M = 0.25               # metres
PASSENGER_COLOR = (235, 235, 235)       # RGB
BAG_ALONG_SIZE_M = 0.5                  # metres, bag length measured along the train
BAG_OUT_SIZE_M = 0.3                    # metres, bag depth measured away from the train
BAG_COLOR = (170, 120, 80)              # RGB

# --- Scenarios (keys 1-7) ---
# Object fields:
#   shape:  "circle" (passenger), "rect" (bag) or "noise" (one spurious LiDAR return)
#   side:   "Top" or "Bottom"
#   along_m: metres from the start of the train section
#   dist_m:  metres from the train side to the CENTRE of the object
#   circle needs radius_m (metres); rect needs along_size_m and out_size_m (metres)
# blocked_unit: None, or (side, unit number 1-3) for a unit that is blocked/disabled
# expect: what the banner should show once the filters have settled
SCENARIOS = {
    1: {"name": "Clear platform",
        "objects": [],
        "blocked_unit": None,
        "expect": "CLEAR"},
    2: {"name": "Passenger, bottom Caution",
        "objects": [{"shape": "circle", "side": "Bottom", "along_m": 6.0, "dist_m": 1.5,
                     "radius_m": PASSENGER_RADIUS_M}],
        "blocked_unit": None,
        "expect": "CAUTION"},
    3: {"name": "Passenger, bottom Foreign",
        "objects": [{"shape": "circle", "side": "Bottom", "along_m": 6.0, "dist_m": 0.6,
                     "radius_m": PASSENGER_RADIUS_M}],
        "blocked_unit": None,
        "expect": "STOP NOW"},
    4: {"name": "Bag, bottom Foreign",
        "objects": [{"shape": "rect", "side": "Bottom", "along_m": 6.0, "dist_m": 0.5,
                     "along_size_m": BAG_ALONG_SIZE_M, "out_size_m": BAG_OUT_SIZE_M}],
        "blocked_unit": None,
        "expect": "STOP NOW"},
    5: {"name": "Noise point, bottom Foreign",
        "objects": [{"shape": "noise", "side": "Bottom", "along_m": 6.0, "dist_m": 0.5}],
        "blocked_unit": None,
        "expect": "CLEAR"},
    6: {"name": "One unit blocked",
        "objects": [],
        "blocked_unit": ("Bottom", 2),
        "expect": "STOP NOW — SENSOR FAULT"},
    7: {"name": "Top Safe + bottom Foreign",
        "objects": [{"shape": "circle", "side": "Top", "along_m": 3.0, "dist_m": 2.5,
                     "radius_m": PASSENGER_RADIUS_M},
                    {"shape": "circle", "side": "Bottom", "along_m": 8.0, "dist_m": 0.6,
                     "radius_m": PASSENGER_RADIUS_M}],
        "blocked_unit": None,
        "expect": "STOP NOW"},
}
START_SCENARIO = 2                      # key, scenario shown when the program starts

# --- Drawing colours ---
LIDAR_COLOR = (80, 170, 255)            # RGB, LiDAR unit markers
FAULT_LIDAR_COLOR = (110, 110, 110)     # RGB, blocked unit marker
FAULT_X_COLOR = (255, 70, 70)           # RGB, X drawn over a blocked unit
RAY_COLOR = (255, 255, 255, 12)         # RGBA, Clean view fans, last number is opacity 0-255
HIT_RADIUS_PX = 4                       # pixels
SEGMENT_LINE_COLOR = (110, 115, 125)    # RGB, dividers between train segments

# --- Hit point colours by zone name (RGB, bright) ---
HIT_COLORS = {
    "Foreign": (255, 70, 70),
    "Caution": (255, 205, 40),
    "Safe":    (90, 255, 130),
}
IGNORED_HIT_COLOR = (130, 130, 130)     # RGB, rejected points (small cluster, off the train, beyond last zone)
HIT_OUTLINE_COLOR = (15, 15, 15)        # RGB, ring so dots stay visible on any band
HIT_OUTLINE_PX = 1                      # pixels, extra radius of the ring

# --- Cluster rings ---
CLUSTER_CONFIRMED_RING_COLOR = (255, 255, 255)   # RGB, cluster that has persisted long enough
CLUSTER_PENDING_RING_COLOR = (150, 150, 150)     # RGB, valid-size cluster still waiting for persistence
CLUSTER_RING_MARGIN_PX = 8                       # pixels, ring radius beyond the farthest point
CLUSTER_RING_WIDTH_PX = 1                        # pixels

# --- Driver banner ---
# Zones not listed here (e.g. Safe) raise no warning.
BANNER_WARNINGS = {
    "Foreign": ("STOP NOW", (200, 50, 50)),   # text, RGB background
    "Caution": ("CAUTION",  (230, 170, 40)),  # text, RGB background
}
BANNER_CLEAR = ("CLEAR", (60, 160, 90))                          # text, RGB background
BANNER_FAULT = ("STOP NOW — SENSOR FAULT", (200, 50, 50))        # text, RGB background
BANNER_TEXT_COLOR = (20, 20, 20)              # RGB
BANNER_TITLE_FONT_PX = 36                     # pixels
BANNER_DETAIL_FONT_PX = 18                    # pixels

# --- Scenario legend ---
LEGEND_X_PX = 10                              # pixels, left edge
LEGEND_GAP_BELOW_BANNER_PX = 10               # pixels
LEGEND_FONT_PX = 15                           # pixels
LEGEND_PADDING_PX = 8                         # pixels
LEGEND_LINE_GAP_PX = 4                        # pixels between lines
LEGEND_BG_COLOR = (10, 12, 16, 210)           # RGBA, panel background
LEGEND_ACTIVE_COLOR = (60, 100, 160)          # RGB, highlight behind the active scenario

# --- Beam visualization (V key cycles the views) ---
VIEW_MODES = ["Clean", "Beams", "Sweep"]      # names, in cycling order
DEFAULT_VIEW_MODE = 0                         # index into VIEW_MODES, 0 = Clean

# Tints per side, shared by Beams and Sweep
BEAM_TOP_RGB = (190, 120, 255)                # RGB, violet, units on the top side
BEAM_BOTTOM_RGB = (70, 220, 200)              # RGB, teal, units on the bottom side

# Beams view
BEAM_MISS_ALPHA = 28                          # opacity 0-255, rays that reach max range
BEAM_HIT_ALPHA = 150                          # opacity 0-255, rays that hit something
BEAM_END_MISS_ALPHA = 70                      # opacity 0-255, endpoint dot at max range
BEAM_END_HIT_ALPHA = 255                      # opacity 0-255, endpoint dot on a hit
BEAM_END_MISS_RADIUS_PX = 1                   # pixels
BEAM_END_HIT_RADIUS_PX = 2                    # pixels
BEAM_LABEL_FONT_PX = 14                       # pixels, T1-T3 / B1-B3 labels
BEAM_LABEL_COLOR = (20, 20, 20)               # RGB
BEAM_LABEL_GAP_PX = 3                         # pixels between marker and label

# Sweep view
SCAN_RATE_HZ = 2.0                            # sweeps per second (visual only, separate from DETECTION_SCAN_HZ)
SWEEP_PHASE_OFFSET = 1.0 / 6.0                # fraction of one sweep between neighbouring units
SWEEP_TRAIL_DEG = 20.0                        # degrees of fading trail behind the head
SWEEP_HEAD_ALPHA = 255                        # opacity 0-255, the leading beam
SWEEP_TRAIL_START_ALPHA = 150                 # opacity 0-255, trail just behind the head (fades to 0)
SWEEP_HEAD_WIDTH_PX = 2                       # pixels
SWEEP_TIP_COLOR = (255, 255, 255)             # RGB, dot at the end of the leading beam
SWEEP_TIP_RADIUS_PX = 3                       # pixels

# Corner info panel (top right, under the banner)
INFO_FONT_PX = 15                             # pixels
INFO_MARGIN_PX = 10                           # pixels from window edge and banner
INFO_PADDING_PX = 8                           # pixels
INFO_BG_COLOR = (10, 12, 16, 210)             # RGBA

# --- Foreign-body editor (Phase 5C) ---
# Key -> body type. "shape" is circle, rect or noise. Sizes in metres.
BODY_TYPES = {
    "P": {"kind": "Person", "shape": "circle", "radius_m": 0.25},                      # metres
    "B": {"kind": "Bag",    "shape": "rect",   "along_size_m": 0.5, "out_size_m": 0.3},  # metres
    "O": {"kind": "Box",    "shape": "rect",   "along_size_m": 0.4, "out_size_m": 0.4},  # metres
    "N": {"kind": "Noise",  "shape": "noise"},                                          # single spurious return
}
BOX_COLOR = (120, 140, 200)             # RGB, box/debris
NOISE_MARKER_COLOR = (230, 90, 230)     # RGB, the noise point's visible marker
NOISE_MARKER_RADIUS_PX = 6              # pixels, drawn size of the noise marker
GRAB_PADDING_PX = 10                    # pixels, extra grab area around every body's drawn size
DRAG_PRINT_INTERVAL_MS = 200            # milliseconds, minimum gap between "DRAG" lines in the terminal
MAX_FRAME_MS = 100                      # milliseconds, longest frame the simulation clock will count

HOVER_OUTLINE_COLOR = (170, 170, 170)   # RGB, grab area shown when the mouse is over a body
SELECT_OUTLINE_COLOR = (255, 240, 90)   # RGB, selected body
DRAG_OUTLINE_COLOR = (90, 230, 255)     # RGB, body currently being dragged
SELECT_OUTLINE_PX = 2                   # pixels, line width of the selection outline
SELECT_OUTLINE_MARGIN_PX = 5            # pixels, outline distance outside the drawn body
GHOST_OUTLINE_COLOR = (200, 200, 255)   # RGB, preview of the armed body under the cursor

# --- Controls panel ---
CONTROLS_X_PX = 10                      # pixels, left edge
CONTROLS_BOTTOM_MARGIN_PX = 10          # pixels, gap above the bottom of the window