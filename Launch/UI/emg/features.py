"""OpenBCI GUI EMG envelope parsing and a calibrated prototype classifier."""
import json
import math
import statistics

LABELS = ('NEUTRAL', 'CLOSED FIST', 'EXTENDED FINGERS')


def parse_packet(packet):
    data = json.loads(packet)
    if not isinstance(data, dict) or data.get('type') != 'emg':
        raise ValueError('Select EMG (not EMGJoystick or raw TimeSeries) in OpenBCI GUI.')
    values = data.get('data')
    if not isinstance(values, list) or not 1 <= len(values) <= 32:
        raise ValueError('Expected 1–32 normalized EMG channels.')
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or
           not math.isfinite(v) or not 0 <= v <= 1 for v in values):
        raise ValueError('EMG values must be finite normalized activations from 0 to 1.')
    return tuple(float(v) for v in values)


class GestureModel:
    """Nearest-centroid prototype with rejection; not a pretrained gesture model."""
    def __init__(self):
        self.samples = {}
        self.centers = {}
        self.scale = ()
        self.error = 'Capture all three poses before classification.'
        self.candidate = None
        self.since = 0.

    def capture(self, label, samples):
        if label not in LABELS or len(samples) < 15:
            raise ValueError('Capture at least 15 fresh packets for this pose.')
        dimensions = len(samples[0])
        if not dimensions or any(len(s) != dimensions for s in samples):
            raise ValueError('Channel count changed; capture again.')
        if self.samples and any(len(v[0]) != dimensions for v in self.samples.values()):
            self.samples.clear()
        self.samples[label] = list(samples)
        self.centers.clear()
        self.candidate = None
        if set(self.samples) != set(LABELS):
            self.error = 'Capture all three poses before classification.'
            return
        centers = {name: tuple(statistics.mean(c) for c in zip(*rows))
                   for name, rows in self.samples.items()}
        self.scale = tuple(max(.03, math.sqrt(statistics.mean(
            (sample[i]-centers[name][i])**2
            for name, rows in self.samples.items() for sample in rows)))
            for i in range(dimensions))
        for i, name in enumerate(LABELS):
            for other in LABELS[i+1:]:
                if self.distance(centers[name], centers[other]) < 1.5:
                    self.error = f'{name} / {other} overlap. Adjust electrodes or recapture.'
                    return
        self.centers = centers
        self.error = ''

    def distance(self, a, b):
        return math.sqrt(sum(((x-y)/s)**2 for x,y,s in zip(a,b,self.scale))/len(a))

    def predict(self, values, now, fresh=True):
        if not fresh or not self.centers or len(values) != len(self.scale):
            self.candidate = None
            return 'NEUTRAL', 'No fresh calibrated signal' if not fresh else self.error
        ranked = sorted((self.distance(values, center), label)
                        for label, center in self.centers.items())
        if ranked[0][0] > 3 or ranked[1][0]-ranked[0][0] < .6:
            self.candidate = None
            return 'NEUTRAL', 'Uncertain / outside calibration'
        label = ranked[0][1]
        if label != self.candidate:
            self.candidate, self.since = label, now
        if label != 'NEUTRAL' and now-self.since < .25:
            return 'NEUTRAL', 'Gesture transition · waiting for stability'
        return label, 'Calibrated prototype match · verify visually'
