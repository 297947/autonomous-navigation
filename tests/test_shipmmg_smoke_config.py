import pytest

from scripts.smoke_test_shipmmg import validate_rudder_arm


def test_rudder_arm_validation_accepts_consistent_ratio():
    validate_rudder_arm({"L_pp": 100.0, "x_R": -50.0}, -0.5)


def test_rudder_arm_validation_rejects_inconsistent_ratio():
    with pytest.raises(ValueError, match="does not match"):
        validate_rudder_arm({"L_pp": 100.0, "x_R": -42.0}, -0.5)


def test_rudder_arm_validation_requires_explicit_ratio():
    with pytest.raises(ValueError, match="Set a finite"):
        validate_rudder_arm({"L_pp": 100.0, "x_R": -50.0}, None)
