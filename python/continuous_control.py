"""Continuous R27 PID with measured actuator-delay prediction.

The historical controllers remain in control.py for replay. This profile
runs until explicitly stopped, including valid returns outside the ball
calibration range. It never commands outside the ESP32 pulse envelope.
"""
import math
from collections import deque
from statistics import median
from control import (REF, NEUTRAL, LOW, HIGH, DEFAULT_GAINS, position, clip, fuzzy,
                     ServoCompensation)

PROFILE = "continuous_v3"
SUPPORTED_PROFILES = ("continuous_v1", "continuous_v2", PROFILE)
DELAY_S = .23


class ServoSettings:
    """Physical pulse envelope and measured neutral, in integer microseconds."""
    def __init__(self, low=LOW, neutral=1474, high=HIGH, deadband_us=0, center_brake=False, center_hold=False):
        if any(isinstance(value, bool) or not isinstance(value, int) for value in (low, neutral, high, deadband_us)):
            raise ValueError("Darbe değerleri tam sayı olmalı (µs)")
        if not 0 < low < neutral < high < 20000:
            raise ValueError("Alt < nötr < üst olmalı; değerler 20 ms PWM periyodu içinde kalmalı")
        if not 0 <= deadband_us <= high-low:
            raise ValueError("Servo boşluğu sıfır ile seçilen darbe aralığı arasında olmalı")
        if not isinstance(center_brake, bool) or not isinstance(center_hold, bool):
            raise ValueError("Merkez seçenekleri açık veya kapalı olmalı")
        self.low, self.neutral, self.high = low, neutral, high
        self.deadband_us = deadband_us
        self.center_brake = center_brake
        self.center_hold = center_hold
        # Keep the original logical/physical neutral offset when possible.
        # The model output is an effort relative to its learned logical base.
        self.logical_neutral = clip(neutral - (1474-NEUTRAL), low+1, high-1)

    def clamp(self, pulse):
        return int(clip(pulse, self.low, self.high))

    def as_dict(self):
        return dict(low=self.low, neutral=self.neutral, high=self.high, deadband_us=self.deadband_us,
                    center_brake=self.center_brake, center_hold=self.center_hold)


class TimedBacklash(ServoCompensation):
    """Complete a measured take-up before accepting another reversal."""
    def __init__(self, authority_recovery=False, servo=None):
        super().__init__("measured_soft")
        self.servo = servo or ServoSettings()
        self.neutral = self.command = self.servo.neutral
        self.authority_recovery = authority_recovery
        self.settle_remaining = 0.
        self.request_direction = 0
        self.request_count = 0

    def update(self, virtual, dt, position=None, velocity=0.):
        low, neutral, high = self.servo.low, self.servo.logical_neutral, self.servo.high
        direction = 1 if virtual > neutral else -1 if virtual < neutral else 0
        if self.backlash_remaining > 0:
            self.backlash_remaining = max(0., self.backlash_remaining-dt)
            if self.backlash_remaining > 0:
                self.command = high if self.last_direction > 0 else low
                return self.command
            # Camera saw the first opposite tilt up to 270 ms after issuing
            # a boundary pulse; allow the remaining mechanical response.
            self.settle_remaining = .07
        if self.settle_remaining > 0:
            self.settle_remaining = max(0., self.settle_remaining-dt)
            self.command = self.servo.clamp(self.neutral + (3 if self.last_direction > 0 else -3))
            return self.command
        if not direction:
            self.request_direction = self.request_count = 0
            if self.command > self.neutral:
                self.return_remaining = .20
            if self.return_remaining > 0:
                self.return_remaining = max(0., self.return_remaining-dt)
                self.command = self.servo.clamp(self.neutral-2)
            else:
                self.command = self.neutral
            return self.command
        if not self.last_direction or self.last_direction == direction:
            self.last_direction = direction
            self.request_direction = self.request_count = 0
            # A large persistent position error plus saturated PID demand
            # must have its available physical authority. The preceding
            # camera trial showed 1471 could remain ineffective at the far
            # end even while the virtual PID was saturated at 1466.
            # Preserve far-end recovery for strong inward requests before
            # the calibrated soft mapping would jump back to 1471 us.
            boundary = low if position is not None and position > REF+20 and virtual <= low+3 else virtual
            if (self.authority_recovery and position is not None and boundary in (low,high)
                    and abs(REF-position)>10 and direction*(REF-position)>0):
                self.command = boundary
                self.return_remaining = 0.
                return self.command
            self.return_remaining = 0.
            offset = 3 if direction > 0 else -2 if virtual == neutral-1 else -3
            self.command = self.servo.clamp(self.neutral+offset)
            return self.command
        if direction != self.request_direction:
            self.request_direction, self.request_count = direction, 1
        else:
            self.request_count += 1
        if self.request_count < 2:
            # Do not interpret one noisy sign change as mechanical reversal.
            return self.command
        self.last_direction = direction
        self.request_direction = self.request_count = 0
        self.return_remaining = 0.
        self.backlash_remaining = .20
        self.command = high if direction > 0 else low
        return self.command


class ProportionalBacklash(TimedBacklash):
    """Use measured lost motion on reversal, then a continuous effort map."""
    def __init__(self, servo):
        super().__init__(authority_recovery=True, servo=servo)
        self.takeup_pulse = servo.neutral
        self.center_brake_event = False
        self.center_holding = False

    def map_effort(self, virtual, direction):
        servo = self.servo
        physical_span = servo.high-servo.neutral if direction > 0 else servo.neutral-servo.low
        logical_span = servo.high-servo.logical_neutral if direction > 0 else servo.logical_neutral-servo.low
        minimum_offset = min(physical_span, (servo.deadband_us+1)//2)
        effort = abs(virtual-servo.logical_neutral)
        fraction = (effort-1)/(logical_span-1) if logical_span > 1 else 1.
        offset = minimum_offset + fraction*(physical_span-minimum_offset)
        return servo.clamp(servo.neutral + direction*int(offset+.5))

    def update(self, virtual, dt, position=None, velocity=0.):
        self.center_brake_event = False
        neutral = self.servo.logical_neutral
        direction = 1 if virtual > neutral else -1 if virtual < neutral else 0
        if self.servo.center_hold and position is not None:
            # Use the measured neutral only while the ball is close and slow.
            # A wider exit band avoids switching on individual noisy samples.
            position_limit = 5 if self.center_holding else 3
            speed_limit = 12 if self.center_holding else 8
            self.center_holding = abs(REF-position) <= position_limit and abs(velocity) <= speed_limit
            if self.center_holding:
                self.backlash_remaining = self.settle_remaining = self.return_remaining = 0.
                self.last_direction = self.request_direction = self.request_count = 0
                self.command = self.neutral
                return self.command
        if self.backlash_remaining > 0:
            self.backlash_remaining = max(0., self.backlash_remaining-dt)
            if self.backlash_remaining > 0:
                # Near the target, continuing an old take-up pulse after the
                # controller has requested braking can add avoidable overshoot.
                braking = (self.servo.center_brake and position is not None and abs(REF-position) <= 10
                           and abs(velocity) >= 15 and direction == -self.last_direction
                           and direction*velocity < 0)
                if not braking:
                    if self.servo.center_brake:
                        self.request_direction = self.request_count = 0
                    return self.takeup_pulse
                if self.request_direction == direction:
                    self.request_count += 1
                else:
                    self.request_direction, self.request_count = direction, 1
                if self.request_count < 2:
                    return self.takeup_pulse
                self.backlash_remaining = 0.
                self.center_brake_event = True

        if not direction:
            return super().update(virtual, dt, position, velocity)

        desired = self.map_effort(virtual, direction)
        # A confirmed reversal takes up lost motion relative to the last sent
        # pulse, rather than jumping to an endpoint regardless of demand.
        needs_takeup = direction != self.last_direction or direction*(self.command-self.neutral) <= 0
        if needs_takeup:
            if not self.center_brake_event:
                if self.request_direction == direction:
                    self.request_count += 1
                else:
                    self.request_direction, self.request_count = direction, 1
            if self.request_count < 2:
                return self.command

            takeup = self.command + direction*self.servo.deadband_us
            self.takeup_pulse = self.servo.clamp(max(desired, takeup) if direction > 0 else min(desired, takeup))
            self.command = self.takeup_pulse
            self.backlash_remaining = .27
        else:
            self.command = desired

        self.last_direction = direction
        self.request_direction = self.request_count = 0
        self.return_remaining = 0.
        return self.command


class ContinuousPID:
    def __init__(self, raw, gains=DEFAULT_GAINS, delay_s=DELAY_S, model=None, profile=PROFILE, servo=None, use_fuzzy=False):
        self.gains = tuple(float(v) for v in gains)
        self.delay_s = float(delay_s)
        if len(self.gains) != 3 or not all(math.isfinite(v) and v >= 0 for v in self.gains):
            raise ValueError("PID gains must be finite and nonnegative")
        if not math.isfinite(self.delay_s) or self.delay_s < 0:
            raise ValueError("Delay must be finite and nonnegative")
        self.use_fuzzy = use_fuzzy
        if use_fuzzy in ("fuzzy_v2", "fuzzy_v3"):
            from Bulanik_R27_20261224.candidate import effort as tuned_effort
            self.tuned_effort = tuned_effort
        self.model = model
        self.profile = model.p.get("control_profile",profile) if model else profile
        if self.profile not in SUPPORTED_PROFILES:
            raise ValueError("Unsupported continuous profile")
        self.servo = servo or ServoSettings()
        if self.profile == "continuous_v1" and self.servo.as_dict() != ServoSettings().as_dict():
            raise ValueError("Eski continuous_v1 profili ayarlanabilir servo telafisini desteklemiyor")
        self.neutral = self.servo.logical_neutral
        self.raw_window = deque([raw]*3,maxlen=3)
        self.x = position(raw)
        self.v = self.integral = self.j = 0.
        self.target = float(self.neutral)
        self.filtered_raw = self.last_raw = raw
        self.jump_pending = False
        self.quality = "nominal"
        self.predicted_error = REF-self.x
        self.virtual = self.neutral
        self.pulse = self.neutral
        if self.servo.deadband_us:
            self.compensation = ProportionalBacklash(self.servo)
        elif self.profile != "continuous_v1":
            self.compensation = TimedBacklash(self.profile == PROFILE, self.servo)
        else:
            self.compensation = ServoCompensation("measured_reverse")

    @property
    def error(self):
        return REF-self.x

    def observe(self, raw, dt):
        # A valid isolated return is held for one sample, then the next
        # return is accepted even outside the ball calibration interval.
        # This filters a spike without ending the user's running session.
        self.quality = "nominal" if 139 <= raw <= 190 else "outside_reference"
        if raw >= 203:
            self.quality = "empty_like"
        if self.profile != "continuous_v1":
            self.raw_window.append(raw)
            filtered = median(self.raw_window)
            if abs(raw-filtered) > 16:
                self.quality = "jump_hold"
            raw = filtered
        elif abs(raw-self.last_raw) > 16 and not self.jump_pending:
            self.jump_pending = True
            self.quality = "jump_hold"
            raw = self.last_raw
        else:
            self.jump_pending = False
            self.last_raw = raw
        self.filtered_raw = raw
        dt = clip(dt if math.isfinite(dt) and dt > 0 else .034, .015, .15)
        dx = dt/(.030+dt)*(position(raw)-self.x)
        self.x += dx
        self.v += dt/(.125+dt)*(dx/dt-self.v)

        return dt

    def step(self, raw, dt):
        dt = self.observe(raw, dt)
        # Measured mechanical reversal occurred 0.18–0.27 s after the
        # take-up command. Predict error at that measured horizon instead
        # of increasing the original reference gains.
        kp, ki, kd = self.gains
        damping = .5+.5*clip((abs(self.v)-10)/12, 0., 1.)
        # The reference derivative already anticipates motion by Kd*damping/Kp.
        # Add only the deficient mechanical horizon, avoiding double-counting.
        horizon = self.delay_s
        if self.profile != "continuous_v1" and kp > 0:
            horizon = max(0., self.delay_s-kd*damping/kp)
        self.predicted_error = self.error-horizon*self.v
        pd = kp*self.predicted_error-kd*damping*self.v
        candidate = clip(self.integral+self.error*dt, -24., 24.)
        trial = pd+ki*candidate
        if not ((self.error > 0 and trial > self.servo.high-self.neutral) or
                (self.error < 0 and trial < self.servo.low-self.neutral)):
            self.integral = candidate
        # Training feature J is the actual anti-windup integral in this
        # profile, reproducing the same feature for PID and future MLP.
        self.j = self.integral
        effort = self.model(self.error, self.v, self.j) if self.model else pd+ki*self.j
        if self.use_fuzzy in ("fuzzy_v2", "fuzzy_v3"):
            effort = self.tuned_effort(self.error, self.v, self.servo.high-self.neutral, self.neutral-self.servo.low)
            if self.use_fuzzy == "fuzzy_v3":
                # Keep full braking authority for fast crossings of the target.
                distance = clip((abs(self.error)-5)/15, 0., 1.)
                speed = clip((abs(self.v)-10)/20, 0., 1.)
                weight = max(distance, speed)
                weight = weight*weight*(3-2*weight)
                soft = fuzzy(self.error, self.v, self.neutral, self.servo.low, self.servo.high)
                effort = soft + weight*(effort-soft)
        elif self.use_fuzzy:
            effort = fuzzy(self.error, self.v, self.neutral, self.servo.low, self.servo.high)
        self.target = self.neutral+effort
        if not math.isfinite(self.target):
            raise RuntimeError("BAD_OUTPUT")
        self.virtual = int(clip(self.target, self.servo.low, self.servo.high)+.5)
        self.pulse = self.compensation.update(self.virtual, dt, self.x, self.v)
        return self.pulse

    @property
    def train_candidate(self):
        return self.quality == "nominal" and 139 <= self.filtered_raw <= 190
