"""Conservative landing assistant for the local simulator; no ground truth input."""
from collections import deque


class LandingAssistant:
    def __init__(self):
        self.state = 'IDLE'
        self.started = 0.
        self.samples = deque()
        self.touchdown = False

    def start(self, now):
        self.state, self.started = 'DESCENDING', now
        self.samples.clear()
        self.touchdown = False

    def cancel(self):
        self.state = 'IDLE'
        self.samples.clear()
        self.touchdown = False

    def apply(self, values, now):
        result = dict(values)
        if self.state == 'DESCENDING' and now-self.started > 60:
            self.state = 'HOLD'
        if self.state in ('DESCENDING', 'HOLD'):
            result.update(roll=1500, pitch=1500, yaw=1500,
                          throttle=1200 if self.state == 'DESCENDING' else 1500,
                          altitude_hold=True, angle=True)
        elif self.state == 'LANDED':
            # Keep ARM asserted; stop the altitude controller pushing against
            # the floor. Betaflight's armed idle is distinct from disarming.
            result.update(roll=1500, pitch=1500, yaw=1500, throttle=1000,
                          altitude_hold=False, position_hold=False, angle=True)
        return result

    def observe(self, telemetry, now):
        manual_descent = (self.state == 'IDLE' and telemetry.get('flight_started')
                          and (telemetry.get('pilot_throttle', 1500) < 1450 or self.touchdown))
        if self.state != 'DESCENDING' and not manual_descent:
            if self.state != 'LANDED':
                self.samples.clear()
                self.touchdown = False
            return
        distance = telemetry.get('range_m_fc', -1)
        tilt = telemetry.get('attitude', (90, 90))
        if (not telemetry.get('range_ready') or not .02 <= distance <= .08
                or any(abs(v) > 10 for v in tilt)):
            self.samples.clear()
            self.touchdown = False
            return
        self.samples.append((now, distance, telemetry['altitude']))
        while len(self.samples)>1 and now-self.samples[0][0] > 1.3:
            self.samples.popleft()
        if len(self.samples) < 6 or now-self.samples[0][0] < .9:
            return
        ranges = [s[1] for s in self.samples]
        heights = [s[2] for s in self.samples]
        if max(ranges)-min(ranges) <= .045 and max(heights)-min(heights) <= .06:
            self.touchdown = True
            if self.state == 'DESCENDING':
                self.state = 'LANDED'
