"""R27/V2.6 control in microseconds. No hardware imports."""
import json
import math
from collections import deque
from statistics import median

REF, NEUTRAL, LOW, HIGH = 125.0, 1470, 1464, 1480
DEFAULT_GAINS = (0.330, 0.012, 0.130)
FILTERED_PID_GAINS = (0.250, 0.006, 0.140)
SMOOTH_PID_GAINS = (0.300, 0.006, 0.140)
FILTER_MODES = ('arduino_v22', 'legacy', 'median3', 'median3_smooth')


def clip(value, low, high):
    return max(low, min(high, value))


def position(raw):
    if raw <= 0 or raw >= 8190 or not math.isfinite(raw):
        raise ValueError('Invalid range')
    points = [(65.5, 50), (106, 75), (139, 100), (169, 125),
              (181.5, 135), (190, 150), (205, 175)]
    raw = clip(raw, points[0][0], points[-1][0])
    for (a, x), (b, y) in zip(points, points[1:]):
        if raw <= b:
            return x + (raw-a)*(y-x)/(b-a)


def stable(values, empty=None, reference=False):
    length = 32 if empty is None else 16
    if len(values) < length:
        return None
    values = list(values)[-length:]
    lo, hi = min(values), max(values)
    mean = sum(values)/length
    half = abs(sum(values[:length//2])-sum(values[length//2:]))
    if empty is None:
        valid = lo >= 184 and hi-lo <= 42 and 203 <= mean <= 300 and half <= 96
    else:
        valid = (hi <= empty-5 and mean <= empty-18 and hi-lo <= 18
                 and half <= 28 and abs(values[-1]-values[-2]) <= 16)
    if reference:
        if empty is None:
            valid = valid and mean <= 240
        else:
            valid = (139 <= lo and hi <= 190 and hi <= empty-5 and hi-lo <= 14
                     and 110 <= position(mean) <= 140 and mean <= empty-18 and half <= 28)
    return mean if valid else None


def stable_empty(values, filter_mode):
    if filter_mode in ('legacy', 'arduino_v22'):
        return stable(values, reference=filter_mode == 'arduino_v22')
    if len(values) < 32:
        return None
    window = list(values)[-32:]
    center = median(window)
    deviation = median(abs(value-center) for value in window)
    drift = abs(median(window[:16])-median(window[16:]))
    return center if 0 < center <= 512 and deviation <= 12 and drift <= 10 else None


def membership(value):
    value = clip(value, -1, 1)
    return max(-value, 0), 1-abs(value), max(value, 0)


def fuzzy(error, velocity, neutral=NEUTRAL, low=LOW, high=HIGH):
    # Existing Sugeno rule table, adapted to the R27 pulse envelope.
    # Full scales from the original fuzzy model; asymmetric pulse bounds.
    e, v = membership(error/50), membership(velocity/250)
    rules = ((0, -1, -2), (1, 0, -1), (2, 1, 0))
    normalized = sum(e[i]*v[j]*rules[i][j] for i in range(3) for j in range(3))/2
    return normalized*(high-neutral if normalized >= 0 else neutral-low)


class MLP:
    def __init__(self, path, experimental=False):
        with open(path, encoding='utf-8') as stream:
            self.p = json.load(stream)
        p = self.p
        if (p['architecture'] != [3, 8, 1] or p['features'] != ['e_mm', 'v_mm_s', 'J_mm_s']
                or p['target'] not in ('target_us_minus_1470', 'target_us_minus_logical_neutral') or p['units'] != 'us'
                or p['activation'] != 'relu' or p['output_activation'] != 'identity'):
            raise ValueError('Incompatible model')
        if not experimental and p.get('profile') != 'R27_JETSON':
            raise ValueError('Expected model trained for the R27 Jetson profile')
        w, b = p['weights'], p['biases']
        numbers = p['mean'] + p['scale'] + b[0] + b[1] + [x for row in w[0]+w[1] for x in row]
        if (len(p['mean']) != 3 or len(p['scale']) != 3 or min(p['scale']) <= 0
                or len(w[0]) != 3 or any(len(r) != 8 for r in w[0])
                or len(w[1]) != 8 or any(len(r) != 1 for r in w[1])
                or len(b[0]) != 8 or len(b[1]) != 1 or not all(map(math.isfinite, numbers))):
            raise ValueError('Invalid model parameters')

    def __call__(self, e, v, j):
        p = self.p
        z = [(a-m)/s for a, m, s in zip((e, v, j), p['mean'], p['scale'])]
        h = [max(0., sum(z[i]*p['weights'][0][i][k] for i in range(3))+p['biases'][0][k])
             for k in range(8)]
        return sum(h[k]*p['weights'][1][k][0] for k in range(8))+p['biases'][1][0]


class Controller:
    def __init__(self, raw_mean, raw, gains=DEFAULT_GAINS, method='pid', model=None,
                 filter_mode='legacy', raw_history=None, neutral_us=NEUTRAL,
                 integrator_mode='legacy', brake_mode='legacy'):
        self.gains, self.method, self.model = gains, method, model
        kp, ki, kd = gains
        if not (.180 <= kp <= .340 and 0 <= ki <= .030 and .055 <= kd <= .140):
            raise ValueError('Gains exceed R27 bounds')
        if filter_mode not in FILTER_MODES:
            raise ValueError('Unknown measurement filter')
        if not isinstance(neutral_us, int) or not LOW <= neutral_us <= HIGH:
            raise ValueError('Neutral must be within the servo pulse envelope')
        if integrator_mode not in ('legacy', 'actuator'):
            raise ValueError('Unknown integral anti-windup mode')
        if brake_mode not in ('legacy', 'immediate'):
            raise ValueError('Unknown brake mode')
        self.integrator_mode = integrator_mode
        self.brake_mode = brake_mode
        self.neutral = neutral_us
        self.target_base = NEUTRAL if method == 'mlp' else neutral_us
        self.filter_mode = filter_mode
        self.skipped = False
        self.cooldown = 0
        if filter_mode == 'arduino_v22' and (method != 'pid' or gains != DEFAULT_GAINS
                or neutral_us != NEUTRAL or integrator_mode != 'legacy' or brake_mode != 'legacy'):
            raise ValueError('Arduino V2.2 profile requires reference PID settings')
        self.position_tau, self.velocity_tau = ((.080, .250) if filter_mode == 'median3_smooth'
                                                else (.030, .125))
        self.raw_window = deque(list(raw_history)[-3:] if raw_history is not None else [raw]*3,
                                maxlen=3)
        self.filtered_raw = median(self.raw_window) if filter_mode.startswith('median3') else raw
        self.x, self.last = position(raw_mean), self.filtered_raw
        self.v = self.raw_v = self.integral = self.j = self.age = 0.
        self.pulse = self.neutral
        self.target = self.target_base + self.effort(initial=True)

    @property
    def error(self):
        return REF-self.x

    def effort(self, dt=0, initial=False):
        e, v = self.error, self.v
        if self.method == 'mlp':
            return self.model(e, v, self.j)
        if self.method == 'fuzzy':
            return fuzzy(e, v, self.neutral)
        kp, ki, kd = self.gains
        damping = .5+.5*clip((abs(v)-10)/12, 0, 1)
        pd = kp*e-kd*damping*v
        if self.integrator_mode == 'actuator':
            # Limit integral contribution in actuator units, not by a fixed
            # error integral that can be too small to overcome static friction.
            candidate = clip(self.integral+e*dt, (LOW-self.neutral)/ki,
                             (HIGH-self.neutral)/ki) if ki > 0 else 0.
        else:
            candidate = clip(self.integral+e*dt, -24, 24)
        trial = pd+ki*candidate
        if not (e > 0 and trial > HIGH-self.neutral or e < 0 and trial < LOW-self.neutral):
            self.integral = candidate
        return pd+ki*self.integral

    def update(self, raw, dt, empty):
        if not .015 <= dt <= .075:
            raise RuntimeError('TIMING')
        reference = self.filter_mode == 'arduino_v22'
        valid_empty = (203 <= empty <= 240 if reference else
                       203 <= empty <= 300 if self.filter_mode == 'legacy' else 0 < empty <= 512)
        if not (0 < raw < 8190 and valid_empty):
            raise RuntimeError('RANGE')
        # A median of the latest three valid returns rejects a single isolated
        # reflection, while two consistent new readings move the estimate.
        if self.filter_mode.startswith('median3'):
            self.raw_window.append(raw)
            self.filtered_raw = median(self.raw_window)
        else:
            self.filtered_raw = raw
        raw = self.filtered_raw
        if raw > empty-5:
            raise RuntimeError('RANGE')
        if reference:
            # Exact V2.2 marginal-reading handling, with no extrapolation.
            if raw < 139 or raw > 190:
                if (raw < 137 or raw > 192 or self.cooldown or dt > .040
                        or abs(raw-self.last) > 16 or abs(self.v) > 22
                        or not 110 <= self.x <= 140 or not 145 <= self.last <= 185):
                    raise RuntimeError('RANGE')
                self.skipped = True
                self.cooldown = 16
                self.pulse = self.neutral
                self.age = 0.
                return self.pulse
            if self.skipped and (dt > .040 or not 145 <= raw <= 185):
                raise RuntimeError('RANGE')
            self.skipped = False
            if self.cooldown:
                self.cooldown -= 1
        if self.filter_mode in ('legacy', 'arduino_v22') and abs(raw-self.last) > 16:
            raise RuntimeError('JUMP')
        self.raw_v += dt/(.125+dt)*((raw-self.last)/dt-self.raw_v)
        if not reference and abs(self.raw_v) > 160:
            raise RuntimeError('SPEED_RAW')
        self.last = raw
        dx = dt/(self.position_tau+dt)*(position(raw)-self.x)
        self.x += dx
        self.v += dt/(self.velocity_tau+dt)*(dx/dt-self.v)
        if not (100 <= self.x <= 150 if reference else 50 <= self.x <= 175) or abs(self.v) > 115:
            raise RuntimeError('SPEED_OR_RANGE')
        self.j = clip(self.j+self.error*dt, -24, 24)
        self.target = self.target_base+self.effort(dt)
        if not math.isfinite(self.target):
            raise RuntimeError('BAD_OUTPUT')
        desired = int(clip(self.target, LOW, HIGH)+.5)
        opposing = (self.v > 22 and desired < self.neutral or self.v < -22 and desired > self.neutral)
        if self.brake_mode == 'immediate' and opposing and desired != self.pulse:
            # PID has requested a bounded pulse against measured motion. Apply
            # it directly instead of delaying through neutral and a slew ramp.
            self.pulse = desired
            self.age = 0.
            return self.pulse
        interval = .050 if opposing else .100
        self.age += dt
        if desired != self.pulse:
            if (self.pulse-self.neutral)*(desired-self.neutral) < 0:
                self.pulse = self.neutral
            elif self.pulse > self.neutral and desired < self.pulse or self.pulse < self.neutral and desired > self.pulse:
                self.pulse = desired
            elif self.age >= interval:
                self.pulse += 1 if desired > self.pulse else -1
            else:
                return self.pulse
            self.age = 0.
        return self.pulse


class ServoCompensation:
    """Pilot inverse of the measured servo-kiris response, in the original bounds.

    The PID continues to produce its original rate-limited virtual pulse.
    The camera sweep measured a neutral-like position at 1474 on the
    increasing branch, a near-sensor tilt at 1472, and an opposite tilt
    at 1476.  The decreasing branch needs a neutral re-approach from below.
    Minor hysteresis loops and the unloaded mechanism are not calibrated.
    """
    neutral = 1474

    def __init__(self, mode='measured'):
        self.mode = mode
        self.command = self.neutral
        self.return_remaining = 0.0
        self.positions = deque(maxlen=18)
        self.kick_direction = 0
        self.kick_time = 0.
        self.cooldown_s = 0.
        self.last_direction = 0
        self.pending_direction = 0
        self.pending_count = 0
        self.backlash_remaining = 0.

    def reversal_pulse(self, demand, dt, velocity):
        """Take up measured backlash only when PID reverses its effort."""
        direction = 1 if demand > NEUTRAL else -1 if demand < NEUTRAL else 0
        if self.backlash_remaining > 0:
            self.backlash_remaining = max(0., self.backlash_remaining-dt)
            if direction and direction != self.last_direction:
                self.backlash_remaining = 0.
            elif self.backlash_remaining > 0:
                return HIGH if self.last_direction > 0 else LOW
        if not direction or direction == self.last_direction:
            self.pending_direction = self.pending_count = 0
            return None
        if not self.last_direction:
            self.last_direction = direction
            return None
        if direction != self.pending_direction:
            self.pending_direction, self.pending_count = direction, 1
        else:
            self.pending_count += 1
        # Two consecutive requests reject isolated sign changes; when the
        # measured speed already exceeds the reference brake threshold, act
        # on the very first opposing request.
        if self.pending_count < 2 and direction*velocity >= -22:
            return None
        self.last_direction = direction
        self.pending_direction = self.pending_count = 0
        self.backlash_remaining = .20
        return HIGH if direction > 0 else LOW

    def kick(self, virtual, dt, position):
        """Short experimental breakaway command after persistent lack of movement."""
        if position is None:
            return None
        self.positions.append(position)
        self.cooldown_s = max(0., self.cooldown_s-dt)
        if self.kick_time > 0:
            self.kick_time = max(0., self.kick_time-dt)
            # Approximately 0.1 s at the boundary, then remove the
            # hysteresis-producing tilt and give the ball time to respond.
            if (virtual-NEUTRAL)*self.kick_direction <= 0:
                self.kick_time = min(self.kick_time, .42)
            if self.kick_time > .42:
                return HIGH if self.kick_direction > 0 else LOW
            if self.kick_time > .22 and self.kick_direction > 0:
                return 1472
            return self.neutral
        e = REF-position
        direction = 1 if virtual > NEUTRAL else -1 if virtual < NEUTRAL else 0
        if (self.cooldown_s == 0 and len(self.positions) == self.positions.maxlen
                and abs(e) > 5 and e*direction > 0):
            earlier = sum(list(self.positions)[:5])/5
            later = sum(list(self.positions)[-5:])/5
            if abs(later-earlier) < 1.5:
                self.kick_direction = direction
                self.kick_time = .49
                self.cooldown_s = 1.2
                self.positions.clear()
                return HIGH if direction > 0 else LOW
        return None

    def update(self, virtual, dt, position=None, velocity=0.):
        if not LOW <= virtual <= HIGH:
            raise RuntimeError('BAD_OUTPUT')
        if self.mode == 'measured_reverse':
            command = self.reversal_pulse(virtual, dt, velocity)
            if command is not None:
                self.return_remaining = 0.
                self.command = command
                return command
        if self.mode == 'measured_kick':
            command = self.kick(virtual, dt, position)
            if command is not None:
                self.return_remaining = 0.
                self.command = command
                return command
        # Use observed distinguishable plateaus, avoiding ineffective 1-us
        # changes.  Larger virtual requests select the remaining measured steps.
        if virtual < NEUTRAL:
            self.return_remaining = 0.0
            if self.mode in ('measured_soft', 'measured_kick', 'measured_reverse'):
                self.command = 1472 if virtual == 1469 else 1471
            else:
                self.command = {1464: 1464, 1465: 1465, 1466: 1466, 1467: 1471, 1468: 1471, 1469: 1472}[virtual]
        elif virtual > NEUTRAL:
            self.return_remaining = 0.0
            if self.mode in ('measured_soft', 'measured_kick', 'measured_reverse'):
                # Middle of the measured 1476–1479 plateau. Avoid the large
                # 1480 step that accelerated the ball in the first trial.
                self.command = 1477
            else:
                self.command = 1476 if virtual <= 1474 else 1480
        else:
            if self.command > self.neutral:
                # Descending directly to 1474 stays on the wrong plateau.
                # Take up at 1472, then approach the neutral from below.
                self.command = 1472
                self.return_remaining = .20
            if self.return_remaining > 0:
                self.return_remaining = max(0., self.return_remaining-dt)
            else:
                self.command = self.neutral
        return self.command
