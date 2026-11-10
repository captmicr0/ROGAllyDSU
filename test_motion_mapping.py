import copy
import unittest
from ally_dsu import Motion, packet, parse_packet, motion_packet, DATA_MSG
from motion_mapping import MappedSensors, defaults, validate_config


class FakeRaw:
    def get_motion(self):
        return Motion(1, 2, 3, 4, 5, 6)
    def status(self):
        return 1, 0
    def start(self):
        pass
    def stop(self):
        pass


class MotionMappingTests(unittest.TestCase):
    def test_defaults_and_pitch(self):
        m = MappedSensors(FakeRaw())
        self.assertEqual(m.get_motion(), Motion(1, 2, 3, -4, 5, 6))

    def test_remap_invert_and_global_per_axis_scale(self):
        cfg = defaults()
        cfg['global_sensitivity'] = 2
        cfg['mapping'][0] = {'source': 'Accel Z', 'invert': True, 'sensitivity': 0.5}
        cfg['mapping'][3] = {'source': 'Gyro Y', 'invert': False, 'sensitivity': 3}
        mapped = MappedSensors(FakeRaw(), cfg)
        self.assertEqual(mapped.get_motion(), Motion(-3, 4, 6, 30, 10, 12))
        pkt = motion_packet(1, 2, 3, mapped.get_motion())
        import struct
        self.assertEqual(struct.unpack_from('<6f', pkt, 76), (-3, 4, 6, 30, 10, 12))

    def test_live_changes(self):
        mapped = MappedSensors(FakeRaw())
        cfg = defaults()
        cfg['mapping'][3]['invert'] = False
        mapped.configure(cfg)
        self.assertEqual(mapped.get_motion().pitch, 4)

    def test_validation_rejects_cross_sensor_and_nan(self):
        cfg = defaults()
        cfg['mapping'][0]['source'] = 'Gyro Z'
        with self.assertRaises(ValueError):
            validate_config(cfg)
        cfg = defaults()
        cfg['global_sensitivity'] = float('nan')
        with self.assertRaises(ValueError):
            validate_config(cfg)


if __name__ == '__main__':
    unittest.main()
