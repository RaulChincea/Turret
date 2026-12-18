import serial
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# ==========================================
# CONFIGURATION
# ==========================================
SERIAL_PORT = "COM3"  # Windows: "COM3" | Linux: "/dev/ttyACM0" or "/dev/ttyUSB0"
BAUD_RATE = 115200
MAX_RANGE_CM = 200.0
UPDATE_INTERVAL_MS = 30

# Calibration & Clutter Filter Settings
CALIBRATION_SWEEPS = 3        # Number of full passes (0->180 or 180->0) to map the room
DIST_TOLERANCE_CM = 8.0       # Object must be this much closer than background to trigger
BACKLASH_DEG = 2              # Angular margin (+/- deg) to absorb servo gear play

# ==========================================
# STATE
# ==========================================
angles_deg = np.arange(0, 181, 1)
angles_rad = np.deg2rad(angles_deg)

live_distances = np.full(181, np.nan)
background = np.full(181, np.nan)
calib_samples = [[] for _ in range(181)]

calibrating = True
completed_sweeps = 0
last_endpoint = None
current_angle_deg = 0

# ==========================================
# SERIAL CONNECTION
# ==========================================
ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.05)

# ==========================================
# PLOT SETUP
# ==========================================
plt.style.use("dark_background")
fig = plt.figure(figsize=(9, 5.5))
ax = fig.add_subplot(111, polar=True)

ax.set_thetamin(0)
ax.set_thetamax(180)
ax.set_ylim(0, MAX_RANGE_CM)
ax.set_theta_zero_location("E")
ax.set_title("Turret — Background-Calibrated Radar (Press 'r' to Recalibrate)", color="#00ff66", pad=15)
ax.grid(color="#00ff66", alpha=0.2, linestyle="--")

# Plot layers
bg_line, = ax.plot([], [], "-", color="#446655", linewidth=1.2, alpha=0.5, label="Background")
static_pts, = ax.plot([], [], "o", color="#228844", markersize=3.5, alpha=0.55, label="Static")
dynamic_pts, = ax.plot([], [], "o", color="#ff3333", markersize=6.5, alpha=0.95, label="New / Moving")
sweep_line, = ax.plot([0, 0], [0, MAX_RANGE_CM], color="#00ff66", linewidth=1.5, alpha=0.7)

ax.legend(loc="upper right", bbox_to_anchor=(1.15, 1.05), fontsize=8, framealpha=0.3)

status_text = ax.text(
    np.deg2rad(90), MAX_RANGE_CM * 1.13,
    "CALIBRATING (0/3 sweeps) — Keep area clear",
    ha="center", va="center", color="#00ccff", fontsize=10, fontweight="bold"
)


def parse_line(raw_line):
    """Parse 'angle_deg,distance_cm' into (int, float), or return None."""
    parts = raw_line.strip().split(",")
    if len(parts) != 2:
        return None
    try:
        angle = int(parts[0])
        dist = float(parts[1])
        if 0 <= angle <= 180:
            return angle, dist
    except ValueError:
        return None
    return None


def finalize_calibration():
    """Compute median background distance per angle and lock the clutter map."""
    global calibrating, background
    background = np.full(181, np.nan)
    for a in range(181):
        if len(calib_samples[a]) > 0:
            background[a] = np.median(calib_samples[a])
    calibrating = False


def reset_calibration():
    """Clear background map and restart calibration."""
    global calibrating, completed_sweeps, last_endpoint, calib_samples, background
    calibrating = True
    completed_sweeps = 0
    last_endpoint = None
    calib_samples = [[] for _ in range(181)]
    background = np.full(181, np.nan)
    bg_line.set_data([], [])


def is_dynamic_target(angle, dist):
    """
    Returns True if the reading is significantly closer than the calibrated
    background within the +/- BACKLASH_DEG neighborhood, or appears in
    previously empty space.
    """
    if np.isnan(dist):
        return False

    lo = max(0, angle - BACKLASH_DEG)
    hi = min(180, angle + BACKLASH_DEG)
    neighborhood = background[lo:hi + 1]
    valid_bg = neighborhood[~np.isnan(neighborhood)]

    # Nothing was detected here during calibration -> new object
    if len(valid_bg) == 0:
        return True

    # Compare against the closest background wall in the angular neighborhood
    closest_bg = np.min(valid_bg)
    return dist < (closest_bg - DIST_TOLERANCE_CM)


def update(_frame):
    global current_angle_deg, completed_sweeps, last_endpoint

    while ser.in_waiting > 0:
        try:
            raw = ser.readline().decode("utf-8", errors="ignore")
        except serial.SerialException:
            break

        parsed = parse_line(raw)
        if parsed is None:
            continue

        angle, dist = parsed
        current_angle_deg = angle
        clean_dist = np.nan if (dist < 0 or dist > MAX_RANGE_CM) else dist
        live_distances[angle] = clean_dist

        if calibrating:
            if not np.isnan(clean_dist):
                calib_samples[angle].append(clean_dist)

            # Count full sweeps by tracking 0 <-> 180 endpoint transitions
            if angle == 0 and last_endpoint != 0:
                if last_endpoint == 180:
                    completed_sweeps += 1
                last_endpoint = 0
            elif angle == 180 and last_endpoint != 180:
                if last_endpoint == 0:
                    completed_sweeps += 1
                last_endpoint = 180

            if completed_sweeps >= CALIBRATION_SWEEPS:
                finalize_calibration()

    # Update sweep beam
    rad = np.deg2rad(current_angle_deg)
    sweep_line.set_data([rad, rad], [0, MAX_RANGE_CM])

    if calibrating:
        valid = ~np.isnan(live_distances)
        static_pts.set_data(angles_rad[valid], live_distances[valid])
        dynamic_pts.set_data([], [])
        status_text.set_color("#00ccff")
        status_text.set_text(
            f"CALIBRATING ({completed_sweeps}/{CALIBRATION_SWEEPS} sweeps) — Keep area clear | Angle: {current_angle_deg:3d}°"
        )
    else:
        # Draw locked background contour
        bg_valid = ~np.isnan(background)
        bg_line.set_data(angles_rad[bg_valid], background[bg_valid])

        # Classify live points into static vs. dynamic
        static_r, static_t = [], []
        dyn_r, dyn_t = [], []

        for a in range(181):
            d = live_distances[a]
            if np.isnan(d):
                continue
            if is_dynamic_target(a, d):
                dyn_t.append(angles_rad[a])
                dyn_r.append(d)
            else:
                static_t.append(angles_rad[a])
                static_r.append(d)

        static_pts.set_data(static_t, static_r)
        dynamic_pts.set_data(dyn_t, dyn_r)

        curr_dist = live_distances[current_angle_deg]
        dist_str = f"{curr_dist:.1f} cm" if not np.isnan(curr_dist) else "Out of range"
        status_text.set_color("#ff5555" if len(dyn_r) > 0 else "#00ff66")
        status_text.set_text(
            f"LIVE | Angle: {current_angle_deg:3d}° | Dist: {dist_str} | Targets: {len(dyn_r)}"
        )

    return bg_line, static_pts, dynamic_pts, sweep_line, status_text


def on_key(event):
    if event.key == "r":
        reset_calibration()


def on_close(_event):
    if ser.is_open:
        ser.close()


fig.canvas.mpl_connect("key_press_event", on_key)
fig.canvas.mpl_connect("close_event", on_close)

ani = animation.FuncAnimation(
    fig,
    update,
    interval=UPDATE_INTERVAL_MS,
    blit=False,
    cache_frame_data=False
)

plt.tight_layout()
plt.show()