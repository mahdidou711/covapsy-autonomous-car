# CoVAPSy hardware and runtime parameters (single source of truth).

# -----------------------------------------------------------------------------
# PWM: general
# -----------------------------------------------------------------------------

PWM_HZ = 50                  # standard servo/ESC PWM frequency

PWM_PROP_CHANNEL = 0         # ESC channel on GPIO 12
PWM_DIR_CHANNEL  = 1         # servo channel on GPIO 13

DUTY_MIN_CLAMP = 5.0         # global lower safety bound
DUTY_MAX_CLAMP = 10.0        # global upper safety bound

# -----------------------------------------------------------------------------
# Steering (servo): calibrated values
# -----------------------------------------------------------------------------

SERVO_DUTY_CENTER = 8.00     # calibrated center
SERVO_DUTY_MIN    = 6.40     # left lock limit
SERVO_DUTY_MAX    = 9.60     # right lock limit

STEER_ANGLE_MAX_DEG = 18.0   # maximum physical steering angle

# -----------------------------------------------------------------------------
# Propulsion (ESC): calibrated values
# -----------------------------------------------------------------------------

ESC_DUTY_NEUTRAL = 7.78      # ESC neutral calibrated on the car

ESC_FWD_DEADBAND = 0.10      # minimum forward threshold (offset above neutral)
ESC_PWM_RANGE    = 1.00      # maximum propulsion PWM delta

ESC_DUTY_FWD_START = ESC_DUTY_NEUTRAL + ESC_FWD_DEADBAND  # minimum forward drive threshold

# -----------------------------------------------------------------------------
# Reverse ESC: calibrated values
# -----------------------------------------------------------------------------

ESC_DUTY_REV_START  = 7.20   # first reverse pulse (double-tap)
ESC_DUTY_REV_STABLE = 7.00   # stable reverse after the double-tap

# -----------------------------------------------------------------------------
# Lidar: RPLidar A2M12
# -----------------------------------------------------------------------------

PORT     = "/dev/ttyUSB0"    # lidar serial port
BAUDRATE = 256000            # A2M12 baud rate

LIDAR_FRESH_MAX_S   = 0.50   # scan considered stale beyond this age
LIDAR_TIMEOUT_TICKS = 15     # stop propulsion after N ticks without a fresh scan
LIDAR_RATE_WIN_S    = 2.0    # scan rate computation window
LIDAR_REUSE_LAST_SCAN = True  # reuse the last fresh scan on timeout

# -----------------------------------------------------------------------------
# Navigation: steering
# -----------------------------------------------------------------------------

NAV_K      = 30.0              # proportional steering gain
NAV_KD     = 0.5               # derivative steering gain (zigzag damping)
NAV_K_AHEAD = 8.0              # corner anticipation sector gain (active)
NAV_EPS    = 1.0               # lateral insensitivity threshold (mm)

DIR_LEFT_SECTOR   = (30, 60)    # left side sector: scan[30..60]
DIR_RIGHT_SECTOR  = (300, 330)  # right side sector: scan[300..330]
AHEAD_LEFT_SECTOR  = (10, 25)   # left anticipation sector: scan[10..25]
AHEAD_RIGHT_SECTOR = (335, 350)  # right anticipation sector: scan[335..350]

# -----------------------------------------------------------------------------
# Navigation: lateral speed
# -----------------------------------------------------------------------------

SPEED_LEFT_SECTOR  = (35, 55)   # left sector for the speed law
SPEED_RIGHT_SECTOR = (305, 325)  # right sector for the speed law
SPEED_EPS          = 1.0        # speed insensitivity threshold (mm)
SPEED_ALPHA        = 3.0        # exponent of the exponential speed law

VITESSE_CROISIERE = 0.30        # active cruise speed
VITESSE_PLANCHER  = 0.25        # minimum speed in tight corners
ESC_SPEED_SCALE_MS = 0.80       # maximum forward speed (user scale)

# -----------------------------------------------------------------------------
# Navigation: front term
# -----------------------------------------------------------------------------

FRONT_SECTOR_HALF = 10          # half-angle of the front sector (degrees)
FRONT_D_REF_MM    = 600         # front reference distance (mm)

# -----------------------------------------------------------------------------
# Control loop
# -----------------------------------------------------------------------------

CONTROL_HZ = 50              # loop frequency
DT_S = 1.0 / CONTROL_HZ      # tick period derived from the target frequency

# -----------------------------------------------------------------------------
# Reverse and escape
# -----------------------------------------------------------------------------

# Stuck detection
STUCK_DIST_MM        = 500   # front distance that increments the stuck counter
STUCK_TICKS          = 6     # consecutive ticks before reversing
STUCK_COOLDOWN_TICKS = 50    # immunity ticks after a reverse

# ESC double-tap sequence
REVERSE_TAP_S   = 0.20       # duration of each double-tap step
REVERSE_DUREE_S = 1.5        # stable reverse duration after the double-tap

# Sectors and thresholds for choosing the reverse side
ESCAPE_LEFT_SECTOR  = (20, 80)    # left sector for the reverse angle choice
ESCAPE_RIGHT_SECTOR = (280, 340)  # right sector for the reverse angle choice
ESCAPE_MIN_PIVOT_MM = 200         # minimum clearance required to pivot
ESCAPE_SYMMETRY_MM  = 100         # minimum left/right gap to choose a side

# -----------------------------------------------------------------------------
# Additional sensors
# -----------------------------------------------------------------------------

SONAR_MATERIEL_PRESENT = True             # sonar physically present
SONAR_ACTIF            = SONAR_MATERIEL_PRESENT  # sonar enabled if the hardware is present
SONAR_ARRIERE_SEUIL_CM = 25               # stop reversing below this threshold

# -----------------------------------------------------------------------------
# Optional logic activation
# -----------------------------------------------------------------------------

STUCK_RECOVERY_ACTIVE = True  # stuck recovery enabled

# -----------------------------------------------------------------------------
# Safety validations (effective under python3 -O)
# -----------------------------------------------------------------------------

# Check that the speed bounds stay consistent with each other.
if not (0.0 < VITESSE_PLANCHER < VITESSE_CROISIERE <= ESC_SPEED_SCALE_MS):
    raise ValueError(
        f"Inconsistent speeds: PLANCHER={VITESSE_PLANCHER} "
        f"CROISIERE={VITESSE_CROISIERE} MAX={ESC_SPEED_SCALE_MS}"
    )
# Simple guards on the main driving parameters.
if not (1.0 <= NAV_K <= 50.0):
    raise ValueError(f"NAV_K out of range: {NAV_K}")
if not (0.0 <= NAV_KD <= 5.0):
    raise ValueError(f"NAV_KD out of range [0.0, 5.0]: {NAV_KD}")
if not (0.0 <= NAV_K_AHEAD <= 20.0):
    raise ValueError(f"NAV_K_AHEAD out of range [0.0, 20.0]: {NAV_K_AHEAD}")
if not (0.1 <= VITESSE_CROISIERE <= 0.8):
    raise ValueError(f"VITESSE_CROISIERE out of range [0.1, 0.8]: {VITESSE_CROISIERE}")
if not (0.5 <= SPEED_ALPHA <= 6.0):
    raise ValueError(f"SPEED_ALPHA out of range [0.5, 6.0]: {SPEED_ALPHA}")
if not (200 <= FRONT_D_REF_MM <= 2000):
    raise ValueError(f"FRONT_D_REF_MM out of range [200, 2000]: {FRONT_D_REF_MM}")
if not (5 <= FRONT_SECTOR_HALF <= 45):
    raise ValueError(f"FRONT_SECTOR_HALF out of range [5, 45]: {FRONT_SECTOR_HALF}")
if not (50 <= ESCAPE_MIN_PIVOT_MM <= 600):
    raise ValueError(f"ESCAPE_MIN_PIVOT_MM out of range [50, 600]: {ESCAPE_MIN_PIVOT_MM}")
if not (0 <= ESCAPE_SYMMETRY_MM <= 500):
    raise ValueError(f"ESCAPE_SYMMETRY_MM out of range: {ESCAPE_SYMMETRY_MM}")
if not (ESC_DUTY_REV_START < ESC_DUTY_NEUTRAL):
    raise ValueError(f"REV_START ({ESC_DUTY_REV_START}) must be < NEUTRAL ({ESC_DUTY_NEUTRAL})")
if CONTROL_HZ <= 0:
    raise ValueError(f"CONTROL_HZ must be > 0: {CONTROL_HZ}")
if not (0.10 <= REVERSE_TAP_S <= 0.50):
    raise ValueError(f"REVERSE_TAP_S out of range: {REVERSE_TAP_S}")
if not (0.3 <= REVERSE_DUREE_S <= 3.0):
    raise ValueError(f"REVERSE_DUREE_S out of range: {REVERSE_DUREE_S}")
# Reject a stuck threshold that is too low or too high.
if not (200 <= STUCK_DIST_MM <= 800):
    raise ValueError(f"STUCK_DIST_MM out of range: {STUCK_DIST_MM}")
