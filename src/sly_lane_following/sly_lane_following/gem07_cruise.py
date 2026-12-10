"""Longitudinal control for a permitted, positive GEM07 cruising request."""
from collections import deque
from statistics import median


class CruiseControl:
    def __init__(self):
        self.samples = deque(maxlen=3)
        self.targets = deque()
        self.reason = 'INACTIVE'
        self.last_tick = None
        self.throttle = 0.
        self.braking = False
        self.over_since = None
        self.filtered_speed = None
        self.release_required = False
        self.release_stamp = None
        self.release_time = None
        self.report_stamp = None
        self.low_reports = 0
        self.previous_low_stamp = None

    def observe_speed(self, stamp, value, fresh):
        if not fresh:
            self.samples.clear()
            return
        if self.samples and stamp <= self.samples[-1][0]:
            return
        self.samples.append((stamp, value))

    def require_release(self):
        self.release_required = True
        self.release_stamp = self.release_time = self.report_stamp = None
        self.low_reports = 0
        self.previous_low_stamp = None

    def released_command_published(self, stamp, now):
        if self.release_required and self.release_stamp is None:
            self.release_stamp, self.release_time = stamp, now

    def observe_brake(self, stamp, value, fresh, threshold):
        if self.release_stamp is None or stamp <= self.release_stamp:
            return
        if self.report_stamp is not None and stamp <= self.report_stamp:
            return
        low = fresh and 0 <= value <= threshold
        self.previous_low_stamp = self.report_stamp if low and self.low_reports else None
        self.report_stamp = stamp
        self.low_reports = self.low_reports + 1 if low else 0

    def release_confirmed(self, now, stamp, feedback, threshold):
        if self.release_time is not None and now-self.release_time >= 3.:
            self.reason = 'CRUISE_RELEASE_TIMEOUT'
            return False
        pair_fresh = (self.previous_low_stamp is not None
                      and 0 <= stamp-self.previous_low_stamp <= 500_000_000)
        if not pair_fresh or not 0 <= feedback <= threshold:
            self.reason = 'WAIT_CRUISE_BRAKE_RELEASE'
            return False
        self.release_required = False
        self.release_stamp = None
        return True

    def bypass(self, reason, throttle, brake):
        self.targets.clear()
        self.over_since = self.last_tick = None
        self.braking = False
        self.reason = reason
        self.filtered_speed = None
        self.throttle = throttle
        if brake > 0:
            self.require_release()

    def command(self, now, stamp, target, raw, brake_feedback, feedback_fresh, cfg):
        dt = 0. if self.last_tick is None else min(.1, max(0., now-self.last_tick))
        self.last_tick = now
        while self.targets and self.targets[0][0] < now-.30:
            self.targets.popleft()
        falling = any(previous-target >= .08 for _, previous in self.targets)
        self.targets.append((now, target))
        speeds = [v for ns,v in self.samples if 0 <= stamp-ns <= 500_000_000]
        self.filtered_speed = median(speeds) if speeds else None
        if not feedback_fresh or self.filtered_speed is None:
            self.reason = 'STALE_CRUISE_FEEDBACK'
            self.throttle = 0.
            return 0., cfg['stop_brake']
        error = self.filtered_speed-target
        if error > .10:
            if self.over_since is None:
                self.over_since = now
            if falling or now-self.over_since >= .10:
                self.braking = True
        else:
            self.over_since = None
            if error <= .03:
                self.braking = False
        if self.braking:
            self.require_release()
            self.reason = 'TARGET_DECREASE_BRAKE' if falling else 'OVERSPEED_BRAKE'
            self.throttle = 0.
            return 0., min(cfg['stop_brake'], .60*error)
        if brake_feedback > cfg['brake_release_max'] and not self.release_required:
            self.require_release()
        if self.release_required and not self.release_confirmed(now, stamp, brake_feedback, cfg['brake_release_max']):
            self.throttle = 0.
            return 0., cfg['stop_brake'] if self.reason == 'CRUISE_RELEASE_TIMEOUT' else 0.
        if raw > target+.10 or error >= 0:
            self.reason = 'COAST'
            self.throttle = 0.
        else:
            self.reason = 'TRACK_SPEED'
            self.throttle = min(cfg['max_throttle'], -cfg['speed_kp']*error, self.throttle+.50*dt)
        return self.throttle, 0.
