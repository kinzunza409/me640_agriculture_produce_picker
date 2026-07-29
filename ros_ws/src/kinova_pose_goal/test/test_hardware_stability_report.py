import importlib.util
import math
from pathlib import Path


REPORT_PATH = Path(__file__).parents[1] / 'scripts' / 'hardware_stability_report.py'
SPEC = importlib.util.spec_from_file_location('hardware_stability_report', REPORT_PATH)
REPORT = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(REPORT)


def axis_quaternion(axis, angle):
    vector = [0.0, 0.0, 0.0]
    vector[axis] = math.sin(angle / 2.0)
    return (*vector, math.cos(angle / 2.0))


def test_world_yaw_is_not_reported_as_tilt():
    reference = REPORT.multiply(
        axis_quaternion(2, 0.8),
        REPORT.multiply(axis_quaternion(1, -0.2), axis_quaternion(0, 0.3)),
    )
    yaw_only = REPORT.multiply(axis_quaternion(2, 0.4), reference)
    roll, pitch, tilt = REPORT.world_tilt_delta(reference, yaw_only)
    assert abs(roll) < 1.0e-9
    assert abs(pitch) < 1.0e-9
    assert tilt < 1.0e-9


def test_world_roll_is_preserved_in_reported_tilt():
    reference = REPORT.multiply(
        axis_quaternion(2, 0.8),
        REPORT.multiply(axis_quaternion(1, -0.2), axis_quaternion(0, 0.3)),
    )
    five_degrees = math.radians(5.0)
    roll_only = REPORT.multiply(axis_quaternion(0, five_degrees), reference)
    roll, pitch, tilt = REPORT.world_tilt_delta(reference, roll_only)
    assert math.isclose(roll, five_degrees, abs_tol=1.0e-9)
    assert abs(pitch) < 1.0e-9
    assert math.isclose(tilt, five_degrees, abs_tol=1.0e-9)
