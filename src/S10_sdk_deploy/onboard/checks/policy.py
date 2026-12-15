"""Compare the unmodified policy and linked on-board objects, before and after a test edit."""
from array import array
import math
import sys
from pathlib import Path


def read(name):
    values = array("f")
    values.frombytes(Path(name).read_bytes())
    assert values.itemsize == 4 and len(values) == 192 * 80
    assert all(math.isfinite(v) for v in values)
    return values


def verify(original, changed, kp0, kd0):
    expected_kp = [kp0, 80., 80., 0.]
    expected_kd = [kd0, 2., 2., .8]
    for frame in range(192):
        offset = frame * 80
        kp_factor = .2 + .8 * (frame / 150) if frame < 150 else 1.
        kd_factor = 1.5 if frame < 150 else 1.
        for axis in range(16):
            kp = changed[offset + axis]
            kd = changed[offset + 32 + axis]
            assert abs(kp - expected_kp[axis % 4] * kp_factor) < 2e-5, (frame, axis, kp)
            assert abs(kd - expected_kd[axis % 4] * kd_factor) < 2e-6, (frame, axis, kd)
            for column in (1, 3, 4):
                idx = offset + column * 16 + axis
                assert original[idx] == changed[idx], (frame, axis, column)
    assert max(original[16:32]) != max(original[-64:-48])


if __name__ == "__main__":
    baseline, reference_edit, initial, edited, restored = map(read, sys.argv[1:])
    assert baseline == initial == restored
    assert reference_edit == edited and initial != edited
    verify(baseline, initial, 80., 2.)
    verify(baseline, edited, 81., 2.1)
    print("PASS: 192 frames x 16 axes x 5 fields, original/edited/restored, including frames 149 and 150")
