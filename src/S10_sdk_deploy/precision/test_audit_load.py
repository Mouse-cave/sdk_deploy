"""Boundary and corruption tests for audit_load.py; no native runtime needed."""
import json
import math
import unittest
from audit_load import unique, validate


def trial(**change):
    info = dict(distance=.44, speed=.05, ripple=.002, drift=.01, yaw=.01,
                tilt=.03, stop=.01, peak=12., rms=[1.]*16, released_rms=[.9]*16,
                slip=.01, contact_ms=0, saturation=0)
    info.update(change)
    return info


class Scores(unittest.TestCase):
    def test_lateral(self):
        for v, d in ((.041,.39), (.059,.56)):
            validate(trial(tracked=True, speed=v, distance=d), {}, 'bounds')
        for key, n in [('speed',.0409), ('speed',.0591), ('distance',.389),
                       ('distance',.561), ('yaw',.07), ('drift',.046)]:
            with self.subTest(key=key, number=n):
                validate(trial(tracked=False, **{key:n}), {}, 'miss')
                with self.assertRaises(ValueError):
                    validate(trial(tracked=True, **{key:n}), {}, 'miss')

    def test_horizontal_edge(self):
        valid = dict(gap_m=.027, after_m=.021)
        validate(trial(passed=True, **valid), {'mm':8}, 'past')
        for key in valid:
            bound = dict(valid, **{key:.02})
            validate(trial(passed=False, **bound), {'mm':8}, 'short')
            with self.assertRaises(ValueError):
                validate(trial(passed=True, **bound), {'mm':8}, 'short')
        validate(trial(), {'mm':0}, 'no edge')
        with self.assertRaises(ValueError):
            validate(trial(passed=False), {'mm':0}, 'no edge')

    def test_read(self):
        with self.assertRaises(ValueError):
            json.loads('{"distance":0.1,"distance":0.45}', object_pairs_hook=unique)
        for name, bad in [('stop',math.nan), ('released_rms',[math.inf]*16),
                          ('rms',[1.]*15), ('peak',.75), ('saturation',-.1),
                          ('tracked',1), ('yaw',True), ('contact_ms',-1)]:
            with self.subTest(name=name):
                with self.assertRaises(ValueError):
                    validate(trial(**dict({'tracked':True}, **{name:bad})), {}, 'bad data')

    def test_unstable(self):
        validate({'error':'instability at 22'}, {}, 'reported')
        with self.assertRaises(ValueError):
            validate({'error':'instability at 22','tracked':True}, {}, 'hidden')


if __name__ == '__main__':
    unittest.main()
