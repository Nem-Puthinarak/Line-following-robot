from flask import Flask, Response, jsonify
import cv2
import numpy as np
import serial
import threading
import time
import glob
import traceback

# =====================================================
# CONFIGURATION
# =====================================================

SERIAL_PORT = None          # None = auto-detect the ESP32
BAUD = 115200

# "DRIVE"     -> "DRIVE,left,right"  (smooth, recommended)
# "DIRECTION" -> "FORWARD,65" / "LEFT,50" / "RIGHT,50" / "STOP,0"
COMMAND_MODE = "DRIVE"

CAMERA_INDEX = 0
FRAME_W = 640
FRAME_H = 480

# ---- line detection ----
BLACK_V_MAX = 110
MIN_LINE_PIXELS = 500

FAR_STRIP = (0.40, 0.65)
NEAR_STRIP = (0.65, 0.95)
FAR_WEIGHT = 0.40
NEAR_WEIGHT = 0.60

# ---- 3-zone view (left / centre / right thirds of the image) ----
ZONE_LEFT_X = 1 / 3         # line left of this  -> LEFT zone
ZONE_RIGHT_X = 2 / 3        # line right of this -> RIGHT zone

# ---- steering ----
BASE_SPEED = 45
MIN_SPEED = 40              # motors stall below this, so small values -> 0
MAX_SPEED = 70
TURN_REVERSE_MAX = 40

KP = 35.0
KD = 2.5
ERROR_SMOOTHING = 0.6
MAX_CORRECTION = 40

# ---- line lost ----
LINE_LOST_GRACE = 0.35
SEARCH_SPEED = 65
SEARCH_FIRST_SWEEP = 2.0
SEARCH_SWEEP_GROWTH = 1.0
SEARCH_TIMEOUT = 15.0
FOUND_CONFIRM_FRAMES = 2

# ---- auto-resume after a stop ----
RESUME_HOLD = 1.0

# ---- DIRECTION mode only ----
TURN_SPEED_MIN = 45
TURN_SPEED_MAX = 60
STRAIGHT_BAND = 20

DEBUG_MASK = True

# =====================================================
# SERIAL
# =====================================================


def find_port():
    by_id = sorted(glob.glob("/dev/serial/by-id/*"))
    if by_id:
        return by_id[0]

    ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    if not ports:
        raise RuntimeError("ESP32 not found - check USB data cable")

    return ports[0]


if SERIAL_PORT is None:
    SERIAL_PORT = find_port()

print("Serial:", SERIAL_PORT)

ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0.01, write_timeout=0.05)
time.sleep(2)  # opening the port resets the ESP32

serial_lock = threading.Lock()

last_cmd = None
last_cmd_time = 0.0


def drain_serial():
    """Throw away anything the ESP32 sends so the input buffer never fills up."""
    try:
        with serial_lock:
            if ser.in_waiting:
                ser.reset_input_buffer()
    except Exception as e:
        print("[SERIAL READ ERROR]", e)


def write_cmd(cmd, force=False):
    global last_cmd, last_cmd_time

    now = time.monotonic()

    # unchanged commands are repeated every 0.1 s as a keep-alive
    if not force and cmd == last_cmd and now - last_cmd_time < 0.10:
        return

    try:
        with serial_lock:
            ser.write((cmd + "\n").encode())
        last_cmd = cmd
        last_cmd_time = now
    except Exception as e:
        print("[SERIAL ERROR]", e)


def send_motors(left, right, force=False):
    left = int(np.clip(left, -255, 255))
    right = int(np.clip(right, -255, 255))

    if COMMAND_MODE == "DRIVE":
        write_cmd(f"DRIVE,{left},{right}", force)
        return

    # ---- DIRECTION mode ----
    if left <= 0 and right <= 0 and left == right:
        write_cmd("STOP,0", force)      # stop (reverse not supported here)
        return

    diff = left - right

    if abs(diff) < STRAIGHT_BAND:
        write_cmd(f"FORWARD,{int(max(left, right, 0))}", force)
    else:
        speed = int(np.clip(abs(diff) / 2, TURN_SPEED_MIN, TURN_SPEED_MAX))
        write_cmd(f"{'RIGHT' if diff > 0 else 'LEFT'},{speed}", force)


def stop_robot(force=True):
    send_motors(0, 0, force=force)


# =====================================================
# CAMERA
# =====================================================

cap = cv2.VideoCapture(CAMERA_INDEX)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

if not cap.isOpened():
    raise RuntimeError("Cannot open camera")

# =====================================================
# LINE DETECTION
# =====================================================

KERNEL = np.ones((5, 5), np.uint8)


def get_mask(frame):
    blur = cv2.GaussianBlur(frame, (5, 5), 0)
    hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, 0), (180, 255, BLACK_V_MAX))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
    return mask


def strip_centroid(mask, y1r, y2r):
    h, w = mask.shape[:2]
    y1 = int(y1r * h)
    y2 = int(y2r * h)

    strip = mask[y1:y2, :]
    M = cv2.moments(strip, binaryImage=True)

    if M["m00"] < MIN_LINE_PIXELS:
        return None

    cx = int(M["m10"] / M["m00"])
    cy = int(M["m01"] / M["m00"]) + y1
    return cx, cy


def detect_line(mask):
    """Returns (found, error -1..1, points)."""
    h, w = mask.shape[:2]

    far = strip_centroid(mask, *FAR_STRIP)
    near = strip_centroid(mask, *NEAR_STRIP)

    points = []
    total = 0.0
    weight = 0.0

    for point, wt in ((far, FAR_WEIGHT), (near, NEAR_WEIGHT)):
        if point is None:
            continue
        cx, cy = point
        points.append(point)
        total += ((cx - w / 2) / (w / 2)) * wt
        weight += wt

    if weight == 0:
        return False, 0.0, points

    return True, total / weight, points


def line_zone(points, w):
    """Zone of the nearest line point: -1 LEFT, 0 CENTER, 1 RIGHT (None = no line)."""
    if not points:
        return None

    cx = points[-1][0]          # near point is appended last

    if cx < ZONE_LEFT_X * w:
        return -1
    if cx > ZONE_RIGHT_X * w:
        return 1
    return 0


# =====================================================
# CONTROL STATE
# =====================================================

frame_lock = threading.Lock()
display_frame = None

state = "FOLLOW"
status_text = "STARTING"

smooth_error = 0.0
last_error = 0.0
last_side = 1               # 1 = line was to the right, -1 = left
last_zone = 0               # last zone the line was seen in: -1 left, 0 centre, 1 right
last_time = time.monotonic()
last_seen = time.monotonic()

search_start = 0.0
search_phase_start = 0.0
search_sweep = 0
search_dir = 1
found_count = 0

last_left = 0
last_right = 0

stopped_since = 0.0

running = True


def shape_speed(speed):
    """Clamp a wheel speed; tiny values only stall the motor so -> 0."""
    speed = float(np.clip(speed, -TURN_REVERSE_MAX, MAX_SPEED))

    if abs(speed) < MIN_SPEED:
        # Only cut to 0 when clearly below the stall speed. Values in between
        # are lifted to MIN_SPEED so the wheel doesn't flick on/off.
        if abs(speed) < MIN_SPEED * 0.5:
            return 0
        return MIN_SPEED if speed > 0 else -MIN_SPEED

    return int(speed)


def set_stopped(text):
    global state, status_text, stopped_since

    state = "STOPPED"
    status_text = text
    stopped_since = time.monotonic()

    print("[STOPPED]", text)
    stop_robot(force=True)


# =====================================================
# LINE FOLLOWING
# =====================================================

def follow(error):
    global smooth_error, last_error, last_side, last_time, last_left, last_right

    now = time.monotonic()
    dt = max(now - last_time, 0.001)

    new_error = ERROR_SMOOTHING * error + (1 - ERROR_SMOOTHING) * smooth_error

    derivative = float(np.clip((new_error - smooth_error) / dt, -3.0, 3.0))

    correction = float(
        np.clip(KP * new_error + KD * derivative, -MAX_CORRECTION, MAX_CORRECTION)
    )

    # slow down on curves
    base = BASE_SPEED - 30 * min(abs(new_error), 1.0)
    base = max(base, MIN_SPEED + 5)

    left = shape_speed(base + correction)
    right = shape_speed(base - correction)

    if new_error > 0.05:
        last_side = 1
    elif new_error < -0.05:
        last_side = -1

    smooth_error = new_error
    last_error = new_error
    last_time = now
    last_left, last_right = left, right

    send_motors(left, right)

    return new_error, left, right


# =====================================================
# LINE SEARCH
# =====================================================

def start_search():
    global state, search_start, search_phase_start, search_sweep, search_dir, found_count

    state = "SEARCH"
    search_start = time.monotonic()
    search_phase_start = search_start
    search_sweep = 0
    found_count = 0

    if last_zone != 0:
        search_dir = last_zone          # line slipped out of the left/right third
    elif last_error > 0.05:
        search_dir = 1
    elif last_error < -0.05:
        search_dir = -1
    else:
        search_dir = last_side

    stop_robot()


def search_step(found, error):
    global state, search_phase_start, search_sweep, search_dir, found_count
    global smooth_error, last_time, last_seen

    now = time.monotonic()

    if found:
        found_count += 1
        stop_robot(force=False)

        if found_count >= FOUND_CONFIRM_FRAMES:
            state = "FOLLOW"
            smooth_error = error
            last_time = now
            last_seen = now
        return

    found_count = 0

    if now - search_start > SEARCH_TIMEOUT:
        set_stopped("LINE LOST - STOPPED")
        return

    sweep_len = SEARCH_FIRST_SWEEP + SEARCH_SWEEP_GROWTH * search_sweep

    if now - search_phase_start >= sweep_len:
        search_dir *= -1
        search_sweep += 1
        search_phase_start = now

    if search_dir == 1:
        send_motors(SEARCH_SPEED, -SEARCH_SPEED)
    else:
        send_motors(-SEARCH_SPEED, SEARCH_SPEED)


# =====================================================
# MAIN STEP
# =====================================================

def control_step():
    global display_frame, state, status_text, last_seen, smooth_error, last_time, last_zone

    drain_serial()

    ret, frame = cap.read()

    if not ret:
        stop_robot()
        status_text = "CAMERA ERROR"
        time.sleep(0.1)
        return

    mask = get_mask(frame)
    found, error, points = detect_line(mask)
    zone = line_zone(points, frame.shape[1])

    if zone is not None:
        last_zone = zone

    now = time.monotonic()

    # ---------------- follow ----------------
    if state == "FOLLOW":

        if found:
            last_seen = now
            error, left, right = follow(error)
            status_text = f"FOLLOW err {error:+.2f} L{left} R{right}"

        elif now - last_seen < LINE_LOST_GRACE:
            status_text = "DROPOUT - keeping steering"
            send_motors(last_left, last_right)

        else:
            start_search()
            status_text = "LINE LOST - SEARCH"

    # ---------------- search ----------------
    elif state == "SEARCH":

        search_step(found, error)

        if state == "SEARCH":
            status_text = f"SEARCH {'RIGHT' if search_dir == 1 else 'LEFT'}"

    # ---------------- stopped (auto-resume) ----------------
    elif state == "STOPPED":

        stop_robot(force=False)

        if found and now - stopped_since >= RESUME_HOLD:
            state = "FOLLOW"
            status_text = "RESUMED"
            smooth_error = error
            last_time = now
            last_seen = now
            print("[RESUME] line visible")

    # ---------------- overlay ----------------
    h, w = frame.shape[:2]

    for (y1r, y2r), color in ((FAR_STRIP, (255, 165, 0)), (NEAR_STRIP, (0, 255, 0))):
        cv2.rectangle(frame, (0, int(y1r * h)), (w - 1, int(y2r * h)), color, 2)

    cv2.line(frame, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)

    # 3 zones: highlight the one the line is in
    zy1 = int(FAR_STRIP[0] * h)
    zy2 = int(NEAR_STRIP[1] * h)
    zx1 = int(ZONE_LEFT_X * w)
    zx2 = int(ZONE_RIGHT_X * w)

    if zone is not None:
        xs = (0, zx1, zx2, w)
        layer = frame.copy()
        cv2.rectangle(layer, (xs[zone + 1], zy1), (xs[zone + 2], zy2), (0, 255, 0), -1)
        cv2.addWeighted(layer, 0.2, frame, 0.8, 0, frame)

    cv2.line(frame, (zx1, zy1), (zx1, zy2), (0, 0, 255), 2)
    cv2.line(frame, (zx2, zy1), (zx2, zy2), (255, 0, 0), 2)

    zone_name = {-1: "LEFT", 0: "CENTER", 1: "RIGHT"}.get(zone, "NONE")
    cv2.putText(frame, "ZONE: " + zone_name, (10, 90),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

    for cx, cy in points:
        cv2.circle(frame, (cx, cy), 8, (0, 0, 255), -1)
        cv2.line(frame, (w // 2, cy), (cx, cy), (255, 255, 0), 2)

    cv2.putText(frame, status_text, (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
    cv2.putText(frame, "STATE: " + state, (10, 60),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)

    if DEBUG_MASK:
        thumb = cv2.cvtColor(cv2.resize(mask, (160, 120)), cv2.COLOR_GRAY2BGR)
        frame[0:120, w - 160:w] = thumb
        cv2.rectangle(frame, (w - 160, 0), (w - 1, 120), (255, 255, 255), 1)

    with frame_lock:
        display_frame = frame


def robot_controller():
    while running:
        loop_start = time.monotonic()

        try:
            control_step()
        except Exception as e:
            print("[CONTROLLER ERROR]", repr(e))
            traceback.print_exc()
            try:
                set_stopped("CONTROLLER ERROR")
            except Exception:
                pass

        time.sleep(max(0, 0.03 - (time.monotonic() - loop_start)))

    stop_robot()


# =====================================================
# WEB (video only; one controller thread, any number of viewers)
# =====================================================

app = Flask(__name__)


def generate_frames():
    while True:
        with frame_lock:
            frame = None if display_frame is None else display_frame.copy()

        if frame is None:
            time.sleep(0.03)
            continue

        ok, buf = cv2.imencode(".jpg", frame)

        if ok:
            yield (b"--frame\r\n"
                   b"Content-Type: image/jpeg\r\n\r\n"
                   + buf.tobytes() + b"\r\n")

        time.sleep(0.04)


@app.route("/")
def index():
    return (
        "<body style='background:#151515;color:white;text-align:center;"
        "font-family:Arial'><h2>Line follower</h2>"
        "<img src='/video_feed' style='width:95%;max-width:900px'></body>"
    )


@app.route("/video_feed")
def video_feed():
    return Response(generate_frames(),
                    mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/status")
def status():
    return jsonify({"state": state, "message": status_text})


if __name__ == "__main__":

    threading.Thread(target=robot_controller, daemon=True).start()

    try:
        app.run(host="0.0.0.0", port=5000, threaded=True, use_reloader=False)
    finally:
        running = False
        time.sleep(0.1)
        stop_robot()
        time.sleep(0.2)
        cap.release()
        ser.close()
