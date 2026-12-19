import jsbsim
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
import serial
import struct
import time
import threading

HITL_MODE = False
VIRTUAL_RC = False

state_lock = threading.Lock()

latest_state = None
stop_event = threading.Event()

STICK_DEFLECTION = 500  # PWM deviation from neutral
THROTTLE_STEP = 50      # 5% per key press

TELEM_WATCHDOG = 0
TELEM_FAILSAFE = 1
TELEM_ARM      = 2
TELEM_HOLD     = 3

rc_lock = threading.Lock()

pressed_keys = set()
throttle_pwm = 1000
arm_requested = False
alt_hold = False

CONTROL_KEYS = set("adwsjlikrh") | {" ", "space"}


def on_key_press(event):
    """Update the virtual RC controls when a key is pressed."""
    global throttle_pwm, arm_requested, alt_hold

    key = (event.key or "").lower()

    if key not in CONTROL_KEYS:
        return

    with rc_lock:
        # Ignore repeated press events while a key is held
        if key in pressed_keys:
            return

        pressed_keys.add(key)

        if key == "i" and arm_requested:
            throttle_pwm = min(2000, throttle_pwm + THROTTLE_STEP)

        elif key == "k":
            throttle_pwm = max(1000, throttle_pwm - THROTTLE_STEP)

        elif key == "r":
            if arm_requested:
                arm_requested = False
                throttle_pwm = 1000
            elif throttle_pwm <= 1050:
                arm_requested = True

        elif key == "h":
            alt_hold = not alt_hold

        elif key in (" ", "space"):
            arm_requested = False
            alt_hold = False
            throttle_pwm = 1000


def on_key_release(event):
    """Remove a released key from the active control set."""
    key = (event.key or "").lower()

    with rc_lock:
        pressed_keys.discard(key)


def get_virtual_rc():
    """Build an RC command from the keys that are currently held down."""
    with rc_lock:
        roll = 1500 + STICK_DEFLECTION * (
            int("d" in pressed_keys) - int("a" in pressed_keys)
        )

        pitch = 1500 + STICK_DEFLECTION * (
            int("w" in pressed_keys) - int("s" in pressed_keys)
        )

        yaw = 1500 + STICK_DEFLECTION * (
            int("l" in pressed_keys) - int("j" in pressed_keys)
        )

        return {
            "roll": roll,
            "pitch": pitch,
            "yaw": yaw,
            "throttle": throttle_pwm if arm_requested else 1000,
            "aux1": 2000 if arm_requested else 1000,
            "aux2": 2000 if alt_hold else 1000
        }

def simulation_loop():
    """Advance JSBSim and exchange sensor, RC, and telemetry packets."""
    global latest_state

    deadline = time.monotonic()
    last_packet = None

    try:
        while not stop_event.is_set():
            packet = read_telemetry()

            if packet is not None:
                last_packet = packet
                apply_telemetry(packet)

            if not fdm.run():
                break

            send_sensor_packet()

            if VIRTUAL_RC:
                send_rc_packet(**get_virtual_rc())

            snapshot = capture_state()
            snapshot["telemetry"] = last_packet

            with state_lock:
                latest_state = snapshot

            deadline += DT
            remaining = deadline - time.monotonic()

            if remaining > 0:
                stop_event.wait(remaining)
            else:
                deadline = time.monotonic()

    finally:
        stop_event.set()

def capture_state():
    """Read the current aircraft state and convert distances to SI units."""
    lat = fdm["position/lat-geod-deg"]
    lon = fdm["position/long-gc-deg"]

    return {
        "t": fdm.get_sim_time(),
        "roll": fdm["attitude/phi-deg"],
        "pitch": fdm["attitude/theta-deg"],
        "heading": fdm["attitude/psi-deg"],
        "alt": fdm["position/h-sl-ft"] * 0.3048,
        "speed": fdm["velocities/vt-fps"] * 0.3048,
        "x": (lon - lon0) * 111320 * np.cos(np.radians(lat0)),
        "y": (lat - lat0) * 111320
    }

SERIAL_PORT = "/dev/tty.usbmodem212103"
BAUD_RATE = 115200

SENTINEL = b"\xAA\x55"  # Change to match firmware

PACKET_FORMAT = "<8fI6HI4H4B"
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)

RC_SENTINEL = b"\xA5\x5A\xC3\x3D"
RC_FORMAT = "<6HI"

ser = serial.Serial(
    SERIAL_PORT,
    BAUD_RATE,
    timeout=0,
    write_timeout=0.05
)
rx_buffer = bytearray()

overrun_count = 0

FIELD_NAMES = [
    # IMU
    "ax_g", "ay_g", "az_g",
    "gx_dps", "gy_dps", "gz_dps",
    "roll_deg", "pitch_deg",
    "imu_tick_ms",

    # RC input
    "rc_roll", "rc_pitch", "rc_yaw",
    "rc_throttle", "rc_aux1", "rc_aux2",
    "rc_tick_ms",

    # Servo outputs
    "left_aileron", "right_aileron",
    "left_vtail", "right_vtail",

    # Other
    "throttle_pct", "stab_active", "link_ok", "extra_data"
]

def send_rc_packet(
    roll=1500,
    pitch=1500,
    yaw=1500,
    throttle=1000,
    aux1=1000,
    aux2=1000
):
    """Pack the current RC command and send it to the flight controller."""
    tick_ms = round(fdm.get_sim_time() * 1000) & 0xFFFFFFFF

    payload = struct.pack(
        RC_FORMAT,
        roll,
        pitch,
        yaw,
        throttle,
        aux1,
        aux2,
        tick_ms
    )
    if ser.out_waiting > 100:
        print(f"TX backlog: {ser.out_waiting} bytes")
    ser.write(RC_SENTINEL + payload)

def read_telemetry():
    """Read serial data and return the newest complete telemetry packet."""
    incoming = ser.read(ser.in_waiting)

    if incoming:
        #print(f"RX {len(incoming)} bytes: {incoming.hex(' ')}")
        rx_buffer.extend(incoming)

    latest = None

    while True:
        start = rx_buffer.find(SENTINEL)

        if start == -1:
            # Preserve bytes that might begin a partial sentinel
            keep = len(SENTINEL) - 1
            del rx_buffer[:max(0, len(rx_buffer) - keep)]
            break

        # Discard anything preceding the sentinel
        del rx_buffer[:start]

        frame_size = len(SENTINEL) + PACKET_SIZE

        if len(rx_buffer) < frame_size:
            break

        payload = rx_buffer[len(SENTINEL):frame_size]
        values = struct.unpack(PACKET_FORMAT, payload)

        latest = dict(zip(FIELD_NAMES, values))

        extra = latest["extra_data"]

        latest["watchdog_reset"]   = (extra >> TELEM_WATCHDOG) & 1
        latest["failsafe_active"]   = (extra >> TELEM_FAILSAFE) & 1
        latest["armed"]            = (extra >> TELEM_ARM) & 1
        latest["alt_hold_active"]   = (extra >> TELEM_HOLD) & 1

        del rx_buffer[:frame_size]

    return latest

SERVO_CALIBRATION = {
    "left_aileron":  (900, 1500, 2100, True),
    "right_aileron": (900, 1500, 2100, True),
    "left_vtail":    (1100, 1500, 2000, True),
    "right_vtail":   (1100, 1500, 2000, False),
}


def normalize_pwm(pwm, servo):
    """Convert a servo pulse into a normalized, calibrated deflection."""
    minimum, neutral, maximum, reverse = (
        SERVO_CALIBRATION[servo]
    )

    if pwm >= neutral:
        u = (pwm - neutral) / (maximum - neutral)
    else:
        u = (pwm - neutral) / (neutral - minimum)

    if reverse:
        u = -u

    return np.clip(u, -1.0, 1.0)


def apply_telemetry(packet):
    """Apply controller telemetry to the JSBSim flight-control inputs."""
    la = normalize_pwm(packet["left_aileron"], "left_aileron")
    ra = normalize_pwm(packet["right_aileron"], "right_aileron")

    lv = normalize_pwm(packet["left_vtail"], "left_vtail")
    rv = normalize_pwm(packet["right_vtail"], "right_vtail")

    aileron = (ra - la) / 2
    elevator = (lv + rv) / 2
    rudder = (lv - rv) / 2

    accel_roll = np.degrees(np.arctan2(
        -packet["ay_g"],
        -packet["az_g"]
    ))

    print(
        f"True: {fdm['attitude/phi-deg']:.2f} | "
        f"Estimated: {packet['roll_deg']:.2f} | "
        f"Accel: {accel_roll:.2f} | "
        f"Gyro: {packet['gx_dps']:.2f} | "
        f"Stab: {packet['stab_active']}"
    )

    throttle = packet["throttle_pct"] / 100.0

    fdm["fcs/aileron-cmd-norm"] = aileron
    fdm["fcs/elevator-cmd-norm"] = -elevator
    fdm["fcs/rudder-cmd-norm"] = rudder
    fdm["fcs/throttle-cmd-norm"] = np.clip(
        throttle, 0, 1
    )

# sending spoof sensor data back to the hardware

SENSOR_SENTINEL = b"\xA5\x5A\xC3\x3C"
SENSOR_FORMAT = "<12fI"
SENSOR_SIZE = struct.calcsize(SENSOR_FORMAT)

# Approximate Earth magnetic field in NED, microteslas
MAG_FIELD_NED = np.array([20.0, 0.0, 45.0])

def read_magnetometer():
    """Rotate the simulated magnetic field from NED into the body frame."""
    phi = fdm["attitude/phi-rad"]
    theta = fdm["attitude/theta-rad"]
    psi = fdm["attitude/psi-rad"]

    cr, sr = np.cos(phi), np.sin(phi)
    cp, sp = np.cos(theta), np.sin(theta)
    cy, sy = np.cos(psi), np.sin(psi)

    # Rotation matrix: NED frame -> body frame
    R = np.array([
        [cp*cy,              cp*sy,             -sp],
        [sr*sp*cy-cr*sy,     sr*sp*sy+cr*cy,     sr*cp],
        [cr*sp*cy+sr*sy,     cr*sp*sy-sr*cy,     cr*cp]
    ])

    return R @ MAG_FIELD_NED

def send_sensor_packet():
    """Pack simulated sensor readings and send them to the flight controller."""
    # Accelerometer (g)
    accel = [
        fdm[f"accelerations/n-pilot-{axis}-norm"]
        for axis in ("x", "y", "z")
    ]

    # Gyroscope (degrees/sec)
    gyro = [
        np.degrees(fdm[f"velocities/{axis}-rad_sec"])
        for axis in ("p", "q", "r")
    ]

    # Magnetometer (microteslas)
    mag = read_magnetometer()

    # Altimeter / atmospheric measurements
    pressure = fdm["atmosphere/P-psf"] * 47.88026
    temperature = fdm["atmosphere/T-R"] * 5/9 - 273.15
    altitude = fdm["position/h-sl-ft"] * 0.3048

    # Simulation timestamp
    tick_ms = round(fdm.get_sim_time() * 1000) & 0xFFFFFFFF

    payload = struct.pack(
        SENSOR_FORMAT,
        *accel,
        *gyro,
        *mag,
        pressure,
        temperature,
        altitude,
        tick_ms
    )
    if ser.out_waiting > 100:
        print(f"TX backlog: {ser.out_waiting} bytes")
    ser.write(SENSOR_SENTINEL + payload)

# Running the simulation

DT = 0.01
PLOT_DT = 0.05
HISTORY = 30  # seconds of visible history

# Initialize JSBSim
fdm = jsbsim.FGFDMExec(None)
fdm.load_model("c172p")
fdm.set_dt(DT)

fdm["ic/h-sl-ft"] = 8000.0
fdm["ic/vc-kts"] = 100.0
fdm["ic/gamma-deg"] = 0.0
fdm["ic/phi-deg"] = 0.0
fdm["ic/psi-true-deg"] = 0.0

fdm.run_ic()
fdm["propulsion/set-running"] = -1
fdm["simulation/do_simple_trim"] = 0

# Data storage
keys = ["t", "roll", "pitch", "heading", "alt", "speed", "x", "y"]
data = {
    key: deque(maxlen=int(HISTORY / PLOT_DT))
    for key in keys
}

lat0 = fdm["position/lat-geod-deg"]
lon0 = fdm["position/long-gc-deg"]

# Plot setup
for param in plt.rcParams:
    if param.startswith("keymap."):
        plt.rcParams[param] = [
            key for key in plt.rcParams[param]
            if str(key).lower() not in CONTROL_KEYS
        ]

fig, axes = plt.subplots(2, 3, figsize=(16, 7))
fig.suptitle("JSBSim Live Flight Simulation")

fig.canvas.mpl_connect("key_press_event", on_key_press)
fig.canvas.mpl_connect("key_release_event", on_key_release)


plots = [
    ("roll",    "Roll",     "deg"),
    ("pitch",   "Pitch",    "deg"),
    ("heading", "Heading",  "deg"),
    ("alt",     "Altitude", "m"),
    ("speed",   "Airspeed", "m/s"),
]

lines = {}

for ax, (key, title, units) in zip(axes.flat, plots):
    lines[key], = ax.plot([], [])
    ax.set_title(title)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel(units)
    ax.grid(True)

# Top-down trajectory
ax_path = axes[1, 2]
path_line, = ax_path.plot([], [])
aircraft, = ax_path.plot([], [], "ro")

ax_path.set_title("Ground trajectory")
ax_path.set_xlabel("East (m)")
ax_path.set_ylabel("North (m)")
ax_path.set_aspect("equal", adjustable="datalim")
ax_path.grid(True)

plt.tight_layout(rect=[0, 0, 0.77, 0.94])

telemetry_text = fig.text(
    0.79, 0.88,
    "Waiting for telemetry...",
    fontsize=9,
    fontfamily="monospace",
    verticalalignment="top"
)

def update_telemetry_panel(packet):
    """Refresh the text panel with the latest flight-controller telemetry."""
    if packet is None:
        return

    text = (
        "IMU MEASUREMENTS\n"
        "---------------------\n"
        f"Roll:       {packet['roll_deg']:7.2f} deg\n"
        f"Pitch:      {packet['pitch_deg']:7.2f} deg\n"
        "\n"
        f"Accel X:    {packet['ax_g']:7.3f} g\n"
        f"Accel Y:    {packet['ay_g']:7.3f} g\n"
        f"Accel Z:    {packet['az_g']:7.3f} g\n"
        "\n"
        f"Gyro X:     {packet['gx_dps']:7.2f} d/s\n"
        f"Gyro Y:     {packet['gy_dps']:7.2f} d/s\n"
        f"Gyro Z:     {packet['gz_dps']:7.2f} d/s\n"
        "\n"
        "RC INPUTS (us)\n"
        "---------------------\n"
        f"Roll:       {packet['rc_roll']:4d}\n"
        f"Pitch:      {packet['rc_pitch']:4d}\n"
        f"Yaw:        {packet['rc_yaw']:4d}\n"
        f"Throttle:   {packet['rc_throttle']:4d}\n"
        f"Aux 1:      {packet['rc_aux1']:4d}\n"
        f"Aux 2:      {packet['rc_aux2']:4d}\n"
        "\n"
        "SERVO OUTPUTS (us)\n"
        "---------------------\n"
        f"L Aileron:  {packet['left_aileron']:4d}\n"
        f"R Aileron:  {packet['right_aileron']:4d}\n"
        f"L V-tail:   {packet['left_vtail']:4d}\n"
        f"R V-tail:   {packet['right_vtail']:4d}\n"
        "\n"
        "FLIGHT STATUS\n"
        "---------------------\n"
        f"Throttle:   {packet['throttle_pct']:3d}%\n"
        f"Stabilize:  {'ON' if packet['stab_active'] else 'OFF'}\n"
        f"RC Link:    {'OK' if packet['link_ok'] else 'LOST'}\n"
        f"WDG Reset:  {'YES' if packet['watchdog_reset'] else 'NO'}\n"
    )

    telemetry_text.set_text(text)

def update(frame):
    """Update plots and status text for one animation frame."""
    if stop_event.is_set():
        ani.event_source.stop()
        return

    with state_lock:
        snapshot = latest_state

    if snapshot is None:
        return

    update_telemetry_panel(snapshot["telemetry"])

    # Avoid plotting duplicate samples
    if data["t"] and snapshot["t"] == data["t"][-1]:
        return

    # Store aircraft state
    for key in keys:
        data[key].append(snapshot[key])

    # Update time-series plots
    for ax, (key, _, _) in zip(axes.flat, plots):
        lines[key].set_data(data["t"], data[key])
        ax.relim()
        ax.autoscale_view()

    # Update trajectory
    path_line.set_data(data["x"], data["y"])
    aircraft.set_data([snapshot["x"]], [snapshot["y"]])

    rc = get_virtual_rc()

    # fig.suptitle(
    #     f"HITL | "
    #     f"Arm switch: {'ON' if rc['aux1'] > 1500 else 'OFF'} | "
    #     f"Mode: {'ALT HOLD' if rc['aux2'] > 1500 else 'STAB'} | "
    #     f"Throttle: {(rc['throttle'] - 1000) / 10:.0f}%"
    # )

    packet = snapshot["telemetry"]

    mode = (
        "ALT HOLD" if packet["alt_hold_active"]
        else "STAB" if packet["stab_active"]
        else "MANUAL"
    )

    if packet is not None:
        fig.suptitle(
            f"HITL | "
            f"RC: {'VIRTUAL' if VIRTUAL_RC else 'PHYSICAL'} | "
            f"Armed: {'YES' if packet['armed'] else 'NO'} | "
            f"Mode: {mode} | "
            f"Throttle: {packet['throttle_pct']}% | "
            f"Failsafe: {'ACTIVE' if packet['failsafe_active'] else 'OFF'}"
        )

    ax_path.relim()
    ax_path.autoscale_view()

sim_thread = threading.Thread(
    target=simulation_loop
)

ani = FuncAnimation(
    fig,
    update,
    interval=PLOT_DT * 1000,
    cache_frame_data=False
)

sim_thread.start()

try:
    plt.show()
finally:
    stop_event.set()
    sim_thread.join()
    ser.close()
