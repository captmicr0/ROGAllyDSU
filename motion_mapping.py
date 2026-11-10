"""Live, thread-safe mapping from raw Ally WinRT axes to DSU output axes."""
from __future__ import annotations
import math
import threading
from dataclasses import dataclass

from ally_dsu import Motion

ACCEL = ('Accel X', 'Accel Y', 'Accel Z')
GYRO = ('Gyro X', 'Gyro Y', 'Gyro Z')
OUTPUTS = ('Accel X', 'Accel Y', 'Accel Z', 'Pitch', 'Yaw', 'Roll')
DEFAULT_SOURCES = ('Accel X', 'Accel Y', 'Accel Z', 'Gyro X', 'Gyro Y', 'Gyro Z')
DEFAULT_SIGNS = (1, 1, 1, -1, 1, 1)


def defaults():
    return {'global_sensitivity': 1.0,
            'mapping': [{'source': src, 'invert': sign < 0, 'sensitivity': 1.0}
                        for src, sign in zip(DEFAULT_SOURCES, DEFAULT_SIGNS)]}


def validate_config(data):
    """Return normalized config and reject invalid mappings before applying."""
    global_scale = float(data['global_sensitivity'])
    if not math.isfinite(global_scale) or not 0 <= global_scale <= 100:
        raise ValueError('Overall sensitivity must be 0–100')
    rows = data['mapping']
    if len(rows) != 6:
        raise ValueError('Exactly six output mappings are required')
    normalized = []
    for i, row in enumerate(rows):
        source = str(row['source'])
        allowed = ACCEL if i < 3 else GYRO
        if source not in allowed:
            raise ValueError(f'{OUTPUTS[i]} must use one of {allowed}')
        mult = float(row['sensitivity'])
        if not math.isfinite(mult) or not 0 <= mult <= 100:
            raise ValueError(f'{OUTPUTS[i]} sensitivity must be 0–100')
        normalized.append({'source': source, 'invert': bool(row['invert']), 'sensitivity': mult})
    return {'global_sensitivity': global_scale, 'mapping': normalized}


class MappedSensors:
    """Wrap raw sensor source; configurable live without restarting its process."""
    def __init__(self, sensors, config=None):
        self.sensors = sensors
        self._lock = threading.Lock()
        self._cfg = validate_config(config or defaults())

    def configure(self, config):
        cfg = validate_config(config)
        with self._lock:
            self._cfg = cfg

    def start(self):
        return self.sensors.start()

    def stop(self):
        return self.sensors.stop()

    def status(self):
        return self.sensors.status()

    def get_motion(self):
        sample = self.sensors.get_motion()
        raw = dict(zip(DEFAULT_SOURCES,
                       (sample.ax, sample.ay, sample.az,
                        sample.pitch, sample.yaw, sample.roll)))
        with self._lock:
            cfg = self._cfg
        vals = []
        for row in cfg['mapping']:
            v = raw[row['source']] * cfg['global_sensitivity'] * row['sensitivity']
            vals.append(-v if row['invert'] else v)
        return Motion(*vals)
