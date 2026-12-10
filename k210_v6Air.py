"""Six green lamps with one-lamp recovery after the first complete lock.
FIVE updates the image center. A predicted lamp is never a measured lamp.
Short BOOT press toggles recording; a long press toggles the range correction.
"""
import sensor, image, time, lcd, math, os
video = None  # V5B saves JPEG frames; no video module needed.
try:
    from board import board_info
    from maix import GPIO
except ImportError:
    board_info = None
    GPIO = None
from fpioa_manager import fm
from machine import UART
# Built-in geometry; no external k210_ring_geometry module required.
"""Six approximately equally spaced lamps on one circular entrance.
Heuristic only: assumes full array visible and moderate perspective.
"""
MAX_CANDIDATES = 8
MIN_RADIUS = 6.0
MIN_ASPECT = 0.40
MAX_RADIAL_ERR = 0.36
MAX_GAP_ERR = 0.48
RING = [(math.cos(i*math.pi/3), math.sin(i*math.pi/3)) for i in range(6)]


def squared_distance(a, b):
    return (a[0]-b[0])**2 + (a[1]-b[1])**2


def project(model, point):
    a, b, c, d, tx, ty = model
    x, y = point
    return (a*x+b*y+tx, c*x+d*y+ty)


def fit_affine(reference, measured):
    """Least squares with known one-to-one lamp correspondences."""
    pairs = [(p, q) for p, q in zip(reference, measured) if q is not None]
    n = len(pairs)
    if n < 5:
        return None
    x = sum(p[0] for p, q in pairs)/n
    y = sum(p[1] for p, q in pairs)/n
    u = sum(q[0] for p, q in pairs)/n
    v = sum(q[1] for p, q in pairs)/n
    xx = yy = xy = xu = yu = xv = yv = 0.0
    for p, q in pairs:
        dx, dy, du, dv = p[0]-x, p[1]-y, q[0]-u, q[1]-v
        xx += dx*dx
        yy += dy*dy
        xy += dx*dy
        xu += dx*du
        yu += dy*du
        xv += dx*dv
        yv += dy*dv
    det = xx*yy-xy*xy
    if det <= 0.0001:
        return None
    a, b = (yy*xu-xy*yu)/det, (xx*yu-xy*xu)/det
    c, d = (yy*xv-xy*yv)/det, (xx*yv-xy*xv)/det
    if a*d-b*c <= 0:
        return None
    model = (a, b, c, d, u-a*x-b*y, v-c*x-d*y)
    errors = [squared_distance(project(model, p), q) for p, q in pairs]
    return model, sum(errors)/n, max(errors)


def clockwise(pts, cx, cy):
    return sorted(pts, key=lambda p: math.atan2(p[1]-cy, p[0]-cx))

def fit_six(pts):
    if len(pts) != 6:
        return None
    cx = sum(p[0] for p in pts) / 6.0
    cy = sum(p[1] for p in pts) / 6.0
    xx = sum((p[0]-cx)**2 for p in pts) / 6.0
    yy = sum((p[1]-cy)**2 for p in pts) / 6.0
    xy = sum((p[0]-cx)*(p[1]-cy) for p in pts) / 6.0
    disc = math.sqrt((xx-yy)**2 + 4.0*xy*xy)
    e1, e2 = (xx+yy+disc)/2.0, (xx+yy-disc)/2.0
    if e2 <= 0.0:
        return None
    a, b = math.sqrt(2.0*e1), math.sqrt(2.0*e2)
    if a < MIN_RADIUS or b/a < MIN_ASPECT:
        return None
    phi = 0.5*math.atan2(2.0*xy, xx-yy)
    cs, sn = math.cos(phi), math.sin(phi)
    angles, radial = [], 0.0
    for x,y in pts:
        dx, dy = x-cx, y-cy
        u, v = (cs*dx+sn*dy)/a, (-sn*dx+cs*dy)/b
        radius = math.sqrt(u*u+v*v)
        err = abs(radius-1.0)
        if err > MAX_RADIAL_ERR:
            return None
        radial += err
        angles.append(math.atan2(v,u))
    angles.sort()
    gap_error = 0.0
    for i in range(6):
        nxt = angles[(i+1)%6] + (2.0*math.pi if i == 5 else 0.0)
        gap = nxt-angles[i]
        error = abs(gap-math.pi/3.0)
        if error > MAX_GAP_ERR:
            return None
        gap_error += error
    return (cx,cy,2.0*a,radial+gap_error)

def select_pattern(points):
    points = points[:MAX_CANDIDATES]
    n = len(points)
    best = None
    # 8 candidates -> at most 28 combinations; bounded on K210.
    for a in range(n-5):
        for b in range(a+1,n-4):
            for c in range(b+1,n-3):
                for d in range(c+1,n-2):
                    for e in range(d+1,n-1):
                        for f in range(e+1,n):
                            pts = [points[a],points[b],points[c],points[d],points[e],points[f]]
                            result = fit_six(pts)
                            if result is None:
                                continue
                            cx, cy, diameter, error = result
                            ordered = clockwise(pts, cx, cy)
                            model = fit_affine(RING, ordered)
                            tolerance = max(2.5, diameter*0.10)
                            if model is None or model[2] > tolerance**2:
                                continue
                            # Verify each lamp against a fit made without it.
                            # The residual floor allows nonuniform lamps; the
                            # five-point residual allows real lens distortion.
                            min_prediction_error = max(3.0, diameter*0.06)
                            stable = True
                            for i in range(6):
                                subset = ordered[:]
                                subset[i] = None
                                five = fit_affine(RING, subset)
                                if five is None:
                                    stable = False
                                    break
                                prediction_error = squared_distance(ordered[i], project(five[0], RING[i]))
                                if prediction_error > max(min_prediction_error**2, 36*five[1]):
                                    stable = False
                                    break
                            if stable and (best is None or error < best[3]):
                                best = (cx, cy, diameter, error, ordered)
    return best


def five_candidate(points):
    """Low-cost cold-start hint for five spots, or five plus one extra."""
    count = len(points)
    if count not in (5, 6):
        return None
    best = None
    for omit in range(count if count == 6 else 1):
        sample = points[:omit]+points[omit+1:] if count == 6 else points
        cx = sum(p[0] for p in sample)/5.0
        cy = sum(p[1] for p in sample)/5.0
        ordered = clockwise(sample, cx, cy)
        for start in range(5):
            # Start after the missing vertex. Rotating the regular template
            # gives the same geometry, so only the gap needs to be tried.
            measured = [None]+ordered[start:]+ordered[:start]
            fit = fit_affine(RING, measured)
            if fit is None:
                continue
            proposal = fit_six([project(fit[0], p) for p in RING])
            if proposal is None:
                continue
            tolerance = max(1.8, proposal[2]*0.05)
            if fit[2] <= tolerance**2 and (best is None or fit[1] < best[2]):
                best = (proposal[0], proposal[1], fit[1])
    return best


class LampTrack:
    """Keep an observed six-lamp reference and project it from measured points."""
    def __init__(self, reference, center):
        self.reference = reference
        self.reference_center = center
        self.points = reference
        self.center = center
        self.missing = None
        self.recovery_hits = 0

    def translate(self, shift):
        dx, dy = shift
        self.points = [(x+dx, y+dy) for x, y in self.points]
        self.center = (self.center[0]+dx, self.center[1]+dy)

    def measure(self, points, shift=None):
        expected, expected_center = self.points, self.center
        if shift is not None:
            dx, dy = shift
            expected = [(x+dx, y+dy) for x, y in expected]
            expected_center = (expected_center[0]+dx, expected_center[1]+dy)
        spacing = math.sqrt(min(squared_distance(expected[i], expected[j])
                                for i in range(6) for j in range(i+1, 6)))
        # Gates have disjoint interiors, so a detection can support one lamp.
        gate = min(11.0, 0.44*spacing)
        if gate < 1:
            return None
        tolerance = max(1.6, min(4.5, 0.12*spacing))
        choices = []
        for predicted in expected:
            nearby = [p for p in points if squared_distance(p, predicted) <= gate**2]
            nearby.sort(key=lambda p: squared_distance(p, predicted))
            choices.append(nearby)
        if sum(bool(c) for c in choices) < 5:
            return None
        nearest = [c[0] if c else None for c in choices]
        fits = []
        for missing in range(6):
            used = nearest[:]
            used[missing] = None
            if sum(p is not None for p in used) < 5:
                continue
            variants = [used]
            for i, nearby in enumerate(choices):
                if i == missing:
                    continue
                for alternate in nearby[1:]:
                    variant = used[:]
                    variant[i] = alternate
                    variants.append(variant)
            for measured in variants:
                fit = fit_affine(self.reference, measured)
                if fit is None or fit[2] > tolerance**2:
                    continue
                projected = [project(fit[0], p) for p in self.reference]
                center = project(fit[0], self.reference_center)
                if (squared_distance(center, expected_center) > gate**2 or
                    any(squared_distance(a, b) > (gate*1.65)**2
                        for a, b in zip(expected, projected))):
                    continue
                movement = sum(squared_distance(a, b) for a, b in zip(expected, projected))/6
                fits.append((fit[1]+0.025*movement, missing, measured, projected, center))
        if not fits:
            return None
        # While a lamp is missing, keep a reliable five-point solution that
        # does not depend on any new blob near the missing slot.
        same_missing = [f for f in fits if f[1] == self.missing]
        fits = same_missing or fits
        best = min(fits, key=lambda f: f[0])
        score, missing, measured, projected, center = best
        if any(f[0] <= score+0.5 and
               squared_distance(f[4], center) > max(1.8, gate*0.28)**2 for f in fits):
            return None
        # The sixth detection earns full quality only if it agrees with the
        # location and center predicted independently by the other five.
        recovery_gate = max(1.5, min(2.5, tolerance*0.75)) if self.missing is not None else tolerance
        sixth = [p for p in choices[missing]
                 if squared_distance(p, projected[missing]) <= recovery_gate**2]
        full = None
        if sixth:
            all_points = measured[:]
            all_points[missing] = min(sixth, key=lambda p: squared_distance(p, projected[missing]))
            model = fit_affine(self.reference, all_points)
            geometry = fit_six(all_points)
            if model is not None and geometry is not None and model[2] <= tolerance**2:
                full_center = project(model[0], self.reference_center)
                if squared_distance(full_center, center) <= max(1.0, gate*0.20)**2:
                    full = (all_points, full_center, geometry[2])
        return missing, projected, center, full

    def accept(self, measurement):
        """Update the track; return matched count, missing point, and full diameter."""
        missing, projected, center, full = measurement
        if full is not None and self.missing == missing:
            self.recovery_hits += 1
        elif self.missing is not None:
            self.recovery_hits = 0
        if full is not None and (self.missing is None or self.recovery_hits >= CONFIRM_HITS):
            observed, center, diameter = full
            self.reference = self.points = observed
            self.reference_center = self.center = center
            self.missing = None
            self.recovery_hits = 0
            return 6, None, diameter
        self.points, self.center = projected, center
        self.missing = missing
        return 5, projected[missing], None


# Approximate opposite lamp-center spacing for six lamps 13 cm apart.
DOCK_DIAMETER_M = 0.26
# The camera field of view still needs calibration for physical measurements.
CAMERA_HFOV_DEG = 60.0
FX = 320.0 / (2.0 * math.tan(CAMERA_HFOV_DEG * math.pi / 360.0))
FY = FX  # square pixel assumption; actual underwater calibration required
UNDERWATER_RANGE_SCALE = 1.3  # Empirical approximation for display.
# Light may saturate to white; this adds neutral bright candidates, not proof of green.
THRESHOLDS = [(35,100,-128,-4,-128,127), (92,100,-15,15,-15,15)]
MIN_PIXELS, MIN_AREA, MAX_AREA = 2, 2, 1800
# Conservative bounding-box grouping, not pixel-level morphology.
MERGE_GAP = 2
MERGE_MAX_SPAN = 32
MAX_RAW_BLOBS = 32
VERIFY_MS, CONFIRM_HITS = 4000, 3
FIVE_PROBE_MS, FIVE_PROBE_INTERVAL_MS = 650, 1800
PATTERN_GRACE_MS, LOST_MS = 1600, 4000
PARTIAL_MAX_MS = 1200  # Weaker 3/4-point tracking after the last reliable measurement.
COOLDOWN_MS, COOLDOWN_RADIUS_DEG = 10000, 10.0
PTU_FRESH_MS = 1200
# Sign conventions are preliminary; calibrate for real mounting.
PAN_DEG_PER_PWM, TILT_DEG_PER_PWM = -0.27, 0.18

SCAN, CHECK, PATTERN, LOST, COOLDOWN = 0,1,2,3,4
fm.register(1, fm.fpioa.UART1_RX)
fm.register(0, fm.fpioa.UART1_TX)
uart = UART(UART.UART1, 9600)
boot_key = None
if board_info is not None and GPIO is not None:
    try:
        if board_info.BOOT_KEY in (0,1):
            print('BOOT ERROR: pin conflicts with UART')
        else:
            fm.register(board_info.BOOT_KEY, fm.fpioa.GPIOHS0, force=True)
            boot_key = GPIO(GPIO.GPIOHS0, GPIO.IN, GPIO.PULL_NONE)
    except Exception as exc:
        print('BOOT ERROR:',exc)
lcd.init()
sensor.reset(freq=24000000, dual_buff=1)
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
# Match the separate BOOT exposure test: warm up in automatic mode, then
# request a fixed gain and the experimentally selected exposure.
EXPOSURE_US = 1031  # requested value; actual value depends on the sensor
sensor.set_auto_whitebal(False)
try:
    sensor.set_auto_exposure(True)
    sensor.set_auto_gain(True)
except Exception as exc:
    print('AUTO WARMUP unavailable:',exc)
sensor.skip_frames(time=1500)
gain_status='ERR'
try:
    result=sensor.set_auto_gain(False,gain_db=0)
    if result is False: raise ValueError('fixed 0 dB gain rejected')
    gain_status='0?'
except Exception as exc:
    print('GAIN 0dB unavailable:',exc)
    try:
        result=sensor.set_auto_gain(False)
        if result is False: raise ValueError('gain lock rejected')
        gain_status='LOCK?'
    except Exception as fallback:
        print('GAIN LOCK ERROR:',fallback)
exposure_ok=False
try:
    result=sensor.set_auto_exposure(False,exposure_us=EXPOSURE_US)
    if result is False: raise ValueError('manual exposure rejected')
    exposure_ok=True
except Exception as exc:
    print('MANUAL EXPOSURE ERROR:',exc)
sensor.skip_frames(time=300)
try:
    exposure_readback=sensor.get_exposure_us()
except Exception:
    exposure_readback=None
try:
    gain_readback=sensor.get_gain_db()
except Exception:
    gain_readback=None
print('MANUAL EXP requested_us=',EXPOSURE_US,'readback_us=',exposure_readback,
      'gain_db=',gain_readback,'exposure_request_ok=',exposure_ok,'gain=',gain_status)
auto_status='EXP:%s G:%s'%('1031?' if exposure_ok else 'ERR',gain_status)
clock = time.clock()

state, sequence, check_at, last_seen, hits = SCAN, 0, 0, 0, 0
cx, cy, dist_cm, az_cd, el_cd = 160,120,65535,-32768,-32768
candidate_x,candidate_y = 160,120
candidate_bearing = None
check_x,check_y,check_diameter = 0,0,0
check_points = None
five_probe, five_probe_at = False, None
track = None
history = [] # (nominal yaw, nominal pitch, expiration baseline)
global_cool_at = None
pan_pwm, tilt_pwm, ptu_at = 750,750,None

def tickdiff(a,b):
    return time.ticks_diff(a,b)

def same_observed_pattern(previous, current, limit):
    # The angular sort can wrap at a different lamp between consecutive frames.
    return any(all(squared_distance(previous[i], current[(i+offset)%6]) <= limit**2
                   for i in range(6)) for offset in range(6))


def partial_translation(old_points, new_points):
    # At least three unique matches supporting a common short translation.
    # Ambiguous repeated/symmetric matches cause hold, not an arbitrary move.
    if len(old_points) != 6 or len(new_points) < 3:
        return None
    hypotheses = []
    for ox, oy in old_points:
        for nx, ny in new_points:
            dx, dy = nx-ox, ny-oy
            if dx*dx + dy*dy > 35*35:
                continue
            used = []
            count, error, sum_dx, sum_dy = 0, 0, 0, 0
            for ax, ay in old_points:
                best_i, best_err = -1, 8*8 + 1
                for i in range(len(new_points)):
                    if i in used: continue
                    bx, by = new_points[i]
                    e = (bx-ax-dx)**2 + (by-ay-dy)**2
                    if e < best_err:
                        best_i, best_err = i, e
                if best_i >= 0 and best_err <= 8*8:
                    used.append(best_i)
                    bx, by = new_points[best_i]
                    count += 1
                    error += best_err
                    sum_dx += bx-ax
                    sum_dy += by-ay
            if count >= 3:
                hypotheses.append((count, error, sum_dx/count, sum_dy/count))
    if not hypotheses:
        return None
    best = hypotheses[0]
    for h in hypotheses[1:]:
        if h[0] > best[0] or (h[0] == best[0] and h[1] < best[1]):
            best = h
    for h in hypotheses:
        if h[0] == best[0] and h[1] <= best[1] + 16:
            if (h[2]-best[2])**2 + (h[3]-best[3])**2 > 12*12:
                return None
    return best[2], best[3], best[0]

def read_ptu(now):
    global pan_pwm, tilt_pwm, ptu_at
    available = uart.any()
    data = uart.read(available) if available else None
    telemetry.feed(data,now)
    pan_pwm,tilt_pwm,ptu_at=telemetry.pan,telemetry.tilt,telemetry.ptu_at

def ptu_fresh(now):
    return ptu_at is not None and tickdiff(now,ptu_at) <= PTU_FRESH_MS

def bearing(px,py):
    # Nominal body-relative direction for cooldown only, not measured servo angle.
    az = (pan_pwm-750)*PAN_DEG_PER_PWM + math.atan2(px-160,FX)*180/math.pi
    el = (tilt_pwm-750)*TILT_DEG_PER_PWM + math.atan2(py-120,FY)*180/math.pi
    return az,el

def suppressed(px,py,now):
    global history
    history = [h for h in history if tickdiff(now,h[2]) < COOLDOWN_MS]
    if global_cool_at is not None and tickdiff(now,global_cool_at) < COOLDOWN_MS:
        return True
    if not ptu_fresh(now):
        # Without current gimbal telemetry an angular blacklist cannot be used.
        # Degrade to global cooldown, preserving existing rejection windows.
        return bool(history)
    a,e = bearing(px,py)
    for olda,olde,t in history:
        if (a-olda)**2+(e-olde)**2 < COOLDOWN_RADIUS_DEG**2:
            return True
    return False

def reject(saved_bearing,now):
    global global_cool_at
    if saved_bearing is not None:
        a,e=saved_bearing
        history.append((a,e,now))
        if len(history)>8: del history[0]
    else:
        global_cool_at=now

def send_frame(mode,px,py,count,seq,distance,az,el,flags):
    # V2: A5 02 state x16 y16 count seq range_cm16 az_cd16 el_cd16 flags xor 5A
    p=bytearray(18)
    p[0],p[1],p[2]=0xA5,2,mode
    p[3],p[4]=px&255,(px>>8)&255
    p[5],p[6]=py&255,(py>>8)&255
    p[7],p[8]=min(count,255),seq
    az,el=az&65535,el&65535
    p[9],p[10]=distance&255,(distance>>8)&255
    p[11],p[12]=az&255,(az>>8)&255
    p[13],p[14]=el&255,(el>>8)&255
    p[15]=flags
    xor=0
    for i in range(16): xor ^= p[i]
    p[16],p[17]=xor,0x5A
    uart.write(p)

"""Pure helpers used to build the self-contained K210 V5 program.

No detector, display, GPIO, filesystem, or motor is initialized on import.
"""

def i16(lo, hi):
    value = lo | (hi << 8)
    return value - 65536 if value >= 32768 else value

class Telemetry:
    """Decode legacy PWM B6 frames and last-rendered OLED snapshot B7 frames."""
    def __init__(self):
        self.buf = bytearray()
        self.pan = 750
        self.tilt = 750
        self.ptu_at = None
        self.oled_at = None
        self.oled = None

    def feed(self, data, now):
        if data:
            self.buf.extend(data)
        while self.buf:
            if self.buf[0] == 0xb6:
                size, end = 9, 0x6b
            elif self.buf[0] == 0xb7:
                size, end = 16, 0x7b
            else:
                self.buf = self.buf[1:]
                continue
            if len(self.buf) < size:
                break
            p = self.buf[:size]
            check = 0
            for i in range(size-2): check ^= p[i]
            if p[1] != 1 or p[-1] != end or p[-2] != check:
                self.buf = self.buf[1:]
                continue
            if size == 9:
                self.pan = p[3] | (p[4] << 8)
                self.tilt = p[5] | (p[6] << 8)
                self.ptu_at = now
            else:
                self.oled = (p[3], p[4], p[5], p[6] | (p[7] << 8),
                             i16(p[8],p[9]), i16(p[10],p[11]),
                             p[12] | (p[13] << 8))
                self.oled_at = now
            self.buf = self.buf[size:]
        if len(self.buf) > 64:
            self.buf = bytearray()

class MotionHistory:
    """Bounded image-space alpha/beta history; not physical vehicle pose."""
    def __init__(self, ticks_diff):
        self.diff = ticks_diff
        self.reset()

    def reset(self):
        self.x = self.y = self.vx = self.vy = 0.0
        self.at = None
        self.samples = 0

    def update(self, x, y, now, full):
        if self.at is None:
            self.x, self.y, self.vx, self.vy = float(x), float(y), 0.0, 0.0
            self.at, self.samples = now, 1
            return
        dt_ms = self.diff(now, self.at)
        if dt_ms <= 0:
            return
        if dt_ms > 800:
            self.reset()
            self.update(x, y, now, full)
            return
        dt = max(0.03, min(0.5, dt_ms/1000.0))
        xp, yp = self.x+self.vx*dt, self.y+self.vy*dt
        ex, ey = x-xp, y-yp
        if ex*ex+ey*ey > 55*55:
            if full:
                self.reset()
                self.update(x,y,now,full)
            return
        alpha, beta = (0.7,0.08) if full else (0.4,0.04)
        self.x, self.y = xp+alpha*ex, yp+alpha*ey
        self.vx = max(-120.0, min(120.0, self.vx+beta*ex/dt))
        self.vy = max(-120.0, min(120.0, self.vy+beta*ey/dt))
        self.at = now
        self.samples = min(self.samples+1, 20)

    def predict(self, now):
        if self.at is None or self.samples < 2:
            return None
        age = self.diff(now,self.at)
        if age < 0 or age > 2100:
            return None
        # Predict only a short horizon even if the measurement is old.
        dt = min(0.25, age/1000.0)
        return (max(0,min(319,int(self.x+self.vx*dt))),
                max(0,min(239,int(self.y+self.vy*dt))))

    def hint(self, now):
        pred = self.predict(now)
        if pred is None:
            return (160,120)
        dx = self.vx if abs(self.vx) >= 4 else pred[0]-160
        dy = self.vy if abs(self.vy) >= 4 else pred[1]-120
        return (200 if dx > 0 else 120 if dx < 0 else 160,
                160 if dy > 0 else 80 if dy < 0 else 120)

"""Record helper; host tests inject os/video/time instead of touching hardware."""

class Recorder:
    FRAME_MS = 200
    MAX_MS = 300000
    CSV_HEADER = ('elapsed_ms,frame,k_state,spots,quality,cx,cy,pred_x,pred_y,'
                  'fps,pan_cmd_pwm,tilt_cmd_pwm,pwm_rx_age_ms,oled_state,oled_count,oled_flags,'
                  'oled_dist_cm,oled_az_cd,oled_el_cd,oled_age_ticks,oled_rx_age_ms,'
                  'matched_lamps,missing_x,missing_y\n')

    def __init__(self, os_module, video_module, time_module):
        self.os = os_module
        self.time = time_module
        self.writer = None
        self.csv = None
        self.start_at = self.last_frame = self.last_flush = 0
        self.frames = 0
        self.status = 'IDLE'
        self.base = ''

    def start(self, now):
        if self.csv is not None:
            return False
        try:
            names = [name.lower() for name in self.os.listdir('/sd')]
            base = None
            for n in range(1,10000):
                candidate = 'auv%04d' % n
                if (candidate not in names and candidate+'.csv' not in names and
                    candidate+'.avi' not in names and candidate+'.mp4' not in names):
                    base = candidate
                    break
            if base is None:
                raise ValueError('no free recording name')
            self.os.mkdir('/sd/'+base)
            self.base = base
            self.csv = open('/sd/'+base+'.csv','w')
            self.csv.write(self.CSV_HEADER)
            self.start_at = self.last_frame = self.last_flush = now
            self.frames = 0
            self.status = 'JPG REC'
            print('REC START JPG /sd/'+base+'/ + /sd/'+base+'.csv')
            return True
        except Exception as exc:
            if self.csv is not None:
                self.stop('OPEN ERROR')
            self.status = 'REC ERROR'
            print('REC START ERROR:',exc)
            return False

    def stop(self, reason):
        csv = self.csv
        self.csv = None
        error = False
        if csv is not None:
            try: csv.close()
            except Exception as exc:
                print('REC CSV CLOSE ERROR:',exc)
                error = True
        self.status = 'REC ERROR' if error else 'SAVED'
        print('REC STOP',reason,'frames',self.frames,'file',self.base)

    def tick(self, img, now, values):
        if self.csv is None:
            return
        elapsed = self.time.ticks_diff(now,self.start_at)
        if elapsed >= self.MAX_MS:
            self.stop('TIME LIMIT')
            return
        if self.time.ticks_diff(now,self.last_frame) < self.FRAME_MS:
            return
        try:
            next_frame = self.frames+1
            img.save('/sd/%s/f%05d.jpg' % (self.base,next_frame))
            self.frames = next_frame
            self.csv.write('%d,%d,%s\n' % (elapsed,self.frames,values))
            self.last_frame = now
            if self.time.ticks_diff(now,self.last_flush) >= 2000:
                self.csv.flush()
                self.last_flush = now
        except Exception as exc:
            print('REC WRITE ERROR:',exc)
            self.stop('WRITE ERROR')
            self.status = 'REC ERROR'

class BootButton:
    DEBOUNCE_MS = 40
    LONG_PRESS_MS = 900

    def __init__(self):
        self.raw = self.stable = None
        self.changed_at = 0
        self.pressed_at = None
        self.long_sent = False

    def update(self, level, now):
        if level != self.raw:
            self.raw = level
            self.changed_at = now
        if level != self.stable and tickdiff(now, self.changed_at) >= self.DEBOUNCE_MS:
            previous = self.stable
            self.stable = level
            if level == 0 and previous == 1:
                self.pressed_at = self.changed_at
                self.long_sent = False
            elif level == 1 and self.pressed_at is not None:
                duration = tickdiff(self.changed_at, self.pressed_at)
                self.pressed_at = None
                if not self.long_sent:
                    return 'long' if duration >= self.LONG_PRESS_MS else 'short'
        if (level == 0 and self.pressed_at is not None and not self.long_sent and
            tickdiff(now, self.pressed_at) >= self.LONG_PRESS_MS):
            self.long_sent = True
            return 'long'
        return None


telemetry = Telemetry()
motion = MotionHistory(time.ticks_diff)
recorder = Recorder(os,video,time)
boot_button = BootButton()
underwater = True

def oled_status(now):
    if telemetry.oled_at is None or time.ticks_diff(now,telemetry.oled_at)>1500:
        return None
    return telemetry.oled

def button_check(now):
    global underwater
    if boot_key is None:
        return
    try:
        event = boot_button.update(boot_key.value(), now)
        if event == 'long':
            underwater = not underwater
        elif event == 'short':
            if recorder.csv is None: recorder.start(now)
            else: recorder.stop('BUTTON')
    except Exception as exc:
        print('BOOT READ ERROR:',exc)

def oled_name(value):
    if value is None: return 'UNKNOWN'
    mode=value[0]
    return ('SEARCH','VERIFY','PATTERN','LOST','COOLDOWN')[mode] if mode<5 else 'NO LINK'

def merge_light_boxes(blobs):
    # Half-open bounding boxes. Limit work and cluster size: nearby distinct
    # lamps can still merge, so inspect results on the actual array.
    boxes=[]
    for b in blobs:
        x,y,w,h=b.rect()
        if w*h>MAX_AREA: continue
        boxes.append([x,y,x+w,y+h])
        if len(boxes)>=MAX_RAW_BLOBS: break
    raw_count=len(boxes)
    changed=True
    while changed:
        changed=False
        for i in range(len(boxes)):
            a=boxes[i]
            for j in range(i+1,len(boxes)):
                b=boxes[j]
                dx=max(0,a[0]-b[2],b[0]-a[2])
                dy=max(0,a[1]-b[3],b[1]-a[3])
                merged=[min(a[0],b[0]),min(a[1],b[1]),
                        max(a[2],b[2]),max(a[3],b[3])]
                if (dx<=MERGE_GAP and dy<=MERGE_GAP and
                    merged[2]-merged[0]<=MERGE_MAX_SPAN and
                    merged[3]-merged[1]<=MERGE_MAX_SPAN):
                    boxes[i]=merged
                    boxes.pop(j)
                    changed=True
                    break
            if changed: break
    return boxes,raw_count

while True:
    clock.tick()
    now=time.ticks_ms()
    read_ptu(now)
    button_check(now)
    history=[h for h in history if tickdiff(now,h[2]) < COOLDOWN_MS]
    img=sensor.snapshot()
    blobs=img.find_blobs(THRESHOLDS,pixels_threshold=MIN_PIXELS,
                         area_threshold=MIN_AREA,merge=False)
    boxes,raw_count=merge_light_boxes(blobs)
    pts=[]
    for x0,y0,x1,y1 in boxes:
        px,py=(x0+x1)//2,(y0+y1)//2
        # Apply suppression before the eight-point cap, so rejected spots do
        # not crowd out other candidates in the same frame.
        if suppressed(px,py,now): continue
        # Additional near-identical-center suppression.
        if any((px-q[0])**2+(py-q[1])**2<9 for q in pts): continue
        pts.append((px,py))
        if track is None and len(pts)>=MAX_CANDIDATES: break
    if track is not None and len(pts)>MAX_CANDIDATES:
        pts.sort(key=lambda p: min(squared_distance(p, q) for q in track.points))
        pts = pts[:MAX_CANDIDATES]
    fit = select_pattern(pts) if state in (SCAN, COOLDOWN, CHECK) and len(pts)>=6 else None
    visible=False
    partial_visible=False
    matched = 0
    missing = None
    diameter = None
    if state in (SCAN,COOLDOWN):
        proposal = fit
        if (proposal is None and state==SCAN and len(pts) in (5, 6) and
            (five_probe_at is None or tickdiff(now, five_probe_at)>=FIVE_PROBE_INTERVAL_MS)):
            five_probe_at = now
            proposal = five_candidate(pts)
        if proposal is not None and 0<=proposal[0]<320 and 0<=proposal[1]<240:
            candidate_x,candidate_y=int(proposal[0]),int(proposal[1])
            candidate_bearing=bearing(candidate_x,candidate_y) if ptu_fresh(now) else None
            cx,cy=candidate_x,candidate_y
            state,check_at,hits=CHECK,now,0
            five_probe,check_points=fit is None,None
        else:
            state=COOLDOWN if history or (global_cool_at is not None and tickdiff(now,global_cool_at)<COOLDOWN_MS) else SCAN
    elif state==CHECK:
        if fit is not None and squared_distance(fit, (candidate_x,candidate_y))<=(fit[2]*0.9+15)**2:
            fx,fy,diameter,error,observed=fit
            if five_probe:
                five_probe,check_at=False,now
            if hits and ((fx-check_x)**2+(fy-check_y)**2>18**2 or
                         diameter<check_diameter*0.65 or diameter>check_diameter*1.5 or
                         not same_observed_pattern(check_points, observed, max(5, diameter*0.16))):
                hits=0
            check_x,check_y,check_diameter=fx,fy,diameter
            check_points=observed
            cx,cy=int(fx),int(fy)
            hits+=1
            if hits>=CONFIRM_HITS:
                track=LampTrack(observed, (fx,fy))
                state,last_seen,visible,matched=PATTERN,now,True,6
        else:
            hits=0
        if state==CHECK:
            if five_probe and tickdiff(now,check_at)>=FIVE_PROBE_MS:
                state,five_probe=SCAN,False
                five_probe_at=now
            elif not five_probe and tickdiff(now,check_at)>=VERIFY_MS:
                reject(candidate_bearing,now)
                state=COOLDOWN
    elif state in (PATTERN,LOST):
        age = tickdiff(now,last_seen)
        if state==LOST and age>LOST_MS:
            state,track=SCAN,None
        else:
            measurement = track.measure(pts) if len(pts)>=5 else None
            translation = None
            if measurement is None and len(pts)>=3:
                translation = partial_translation(track.points,pts)
                if translation is not None and len(pts)>=5 and squared_distance(translation, (0,0))>=4**2:
                    measurement = track.measure(pts,translation[:2])
            if measurement is not None:
                matched,missing,diameter=track.accept(measurement)
                cx=max(0,min(319,int(track.center[0]+0.5)))
                cy=max(0,min(239,int(track.center[1]+0.5)))
                state,last_seen=PATTERN,now
                visible,partial_visible=matched==6,matched==5
            else:
                track.recovery_hits=0
                if state==PATTERN and age<=PARTIAL_MAX_MS and translation is not None and len(pts)<5:
                    track.translate(translation[:2])
                    cx=max(0,min(319,int(track.center[0]+0.5)))
                    cy=max(0,min(239,int(track.center[1]+0.5)))
                    partial_visible=True
                    matched=translation[2]
                if age>PATTERN_GRACE_MS:
                    state=LOST

    flags=0
    dist_cm,az_cd,el_cd=65535,-32768,-32768
    if visible and diameter is not None:
        range_scale = UNDERWATER_RANGE_SCALE if underwater else 1.0
        dist_cm=min(65534,int(100.0*FX*DOCK_DIAMETER_M/diameter*range_scale))
        az_cd=int(100*math.atan2(cx-160,FX)*180/math.pi)
        el_cd=int(100*math.atan2(cy-120,FY)*180/math.pi)
        flags=1 # full geometry: demo range and angles
    elif partial_visible and state==PATTERN:
        flags=1 # follow center only; range and angles remain unavailable
    # History is based on actual accepted FULL/PART observations only. It is
    # never sent as a valid AUV measurement; PWM positions are commands.
    if state==PATTERN and (visible or partial_visible):
        motion.update(cx,cy,now,visible)
    elif state in (SCAN,COOLDOWN):
        motion.reset()
    prediction=motion.predict(now)
    tx_x,tx_y=(motion.hint(now) if state==LOST else (cx,cy))
    send_frame(state,tx_x,tx_y,len(pts),sequence,dist_cm,az_cd,el_cd,flags)
    sequence=(sequence+1)&255
    for px,py in pts: img.draw_cross(px,py,color=(0,255,0),scale=3)
    if state==PATTERN and flags&1: img.draw_cross(cx,cy,color=(255,0,0),scale=6)
    missing_x,missing_y=(-1,-1) if missing is None else (int(missing[0]+0.5),int(missing[1]+0.5))
    if missing is not None and 0<=missing_x<320 and 0<=missing_y<240:
        img.draw_cross(missing_x,missing_y,color=(255,255,0),scale=5)
    if prediction is not None and state==LOST:
        img.draw_cross(prediction[0],prediction[1],color=(255,255,0),scale=4)
    q=('FIVE' if matched==5 else 'FULL' if visible else 'PART' if partial_visible
       else 'VERIFY5' if state==CHECK and five_probe else 'HOLD')
    fps=clock.fps()
    oled=oled_status(now)
    img.draw_string(0,0,'S:%d N:%d %s %.1fFPS'%(state,len(pts),q,fps),color=(255,255,255),scale=1)
    if not underwater:
        img.draw_string(292,0,'Air',color=(255,255,255),scale=1)
    oled_count=(' N:%d'%oled[1]) if oled is not None else ''
    img.draw_string(0,15,'OLED:%s%s %s'%(oled_name(oled),oled_count,recorder.status),color=(255,255,255),scale=1)
    if visible and oled is not None and oled[2]&1 and oled[3]!=65535:
        az,el=oled[4],oled[5]
        azs=('%s%d.%02d'%('-' if az<0 else '+',abs(az)//100,abs(az)%100))
        els=('%s%d.%02d'%('-' if el<0 else '+',abs(el)//100,abs(el)%100))
        img.draw_string(0,30,'Ddemo:%d.%02dm AZ:%s'%(dist_cm//100,dist_cm%100,azs),color=(255,255,255),scale=1)
        img.draw_string(0,45,'EL:%s deg'%els,color=(255,255,255),scale=1)
    else:
        img.draw_string(0,30,'D:-- AZ:-- EL:--',color=(255,255,255),scale=1)
    img.draw_string(0,60,auto_status,color=(255,255,255),scale=1)
    img.draw_string(0,75,'RAW:%d MERGED:%d MATCH:%d'%(raw_count,len(boxes),matched),color=(255,255,255),scale=1)
    lcd.display(img)
    if recorder.csv is not None:
        predx,predy=prediction if prediction is not None else (-1,-1)
        if oled is None:
            oled_fields=(-1,-1,-1,-1,-32768,-32768,-1,-1)
        else:
            oled_fields=oled+(time.ticks_diff(now,telemetry.oled_at),)
        pwm_age=time.ticks_diff(now,ptu_at) if ptu_at is not None else -1
        log_pan,log_tilt=(pan_pwm,tilt_pwm) if ptu_fresh(now) else (-1,-1)
        values='%d,%d,%s,%d,%d,%d,%d,%.1f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d' % (
            state,len(pts),q,cx,cy,predx,predy,fps,log_pan,log_tilt,pwm_age,
            oled_fields[0],oled_fields[1],oled_fields[2],oled_fields[3],
            oled_fields[4],oled_fields[5],oled_fields[6],oled_fields[7],
            matched,missing_x,missing_y)
        recorder.tick(img,now,values)
