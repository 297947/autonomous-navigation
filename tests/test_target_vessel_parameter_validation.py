from pathlib import Path

import yaml

from scripts.validate_target_vessel_parameters import (
    BASIC_REQUIRED,
    MANEUVERING_REQUIRED,
    validate_target_vessel_config,
)


def _complete_config():
    basic = {name: 0.1 for name in BASIC_REQUIRED}
    basic.update(
        {
            "L_pp": 100.0,
            "B": 18.0,
            "d": 6.0,
            "x_G": 1.0,
            "D_p": 3.5,
            "m": 1_000_000.0,
            "I_zG": 1.0e9,
            "A_R": 12.0,
            "η": 0.7,
            "m_x": 50_000.0,
            "m_y": 150_000.0,
            "J_z": 2.0e8,
            "x_R": -50.0,
            "x_H": -20.0,
            "x_P": -0.5,
        }
    )
    maneuvering = {name: 0.01 for name in MANEUVERING_REQUIRED}
    sources = [
        {
            "id": "spec",
            "title": "Target vessel technical specification",
            "source_type": "technical_drawing",
            "reference": "evidence/target_vessel_specification.pdf",
        },
        {
            "id": "identification",
            "title": "Target vessel MMG identification dataset",
            "source_type": "system_identification",
            "reference": "evidence/mmg_identification_dataset.csv",
        },
    ]
    provenance = {}
    for name in BASIC_REQUIRED:
        provenance[f"shipmmg_basic_params.{name}"] = {
            "source_id": "spec",
            "locator": f"principal particulars / parameter {name}",
            "method": "manufacturer_spec",
            "uncertainty": "not_reported",
        }
    for name in MANEUVERING_REQUIRED:
        provenance[f"shipmmg_maneuvering_params.{name}"] = {
            "source_id": "identification",
            "locator": f"identified coefficient {name}",
            "method": "identified",
            "dataset_id": "sea-trial-set-01",
            "identification_method": "constrained least squares",
            "uncertainty": "95% confidence interval recorded separately",
        }
    provenance["shipmmg_rho_kg_m3"] = {
        "source_id": "spec",
        "locator": "loading condition and water properties",
        "method": "derived",
        "derivation": "density from documented water temperature and salinity",
        "uncertainty": "not_reported",
    }
    provenance["shipmmg_x_R_over_Lpp"] = {
        "source_id": "spec",
        "locator": "rudder arrangement drawing, x_R / L_pp",
        "method": "derived",
        "derivation": "x_R divided by L_pp",
        "uncertainty": "not_reported",
    }
    return {
        "target_vessel": {
            "vessel_id": "target-vessel-01",
            "vessel_class": "thesis target vessel",
            "loading_condition": "design load condition",
            "scale_basis": "full_scale",
            "scale_to_full": 1.0,
            "coordinate_convention_basis": "ENU axis and rudder/yaw sign tests recorded",
            "model_status": "parameterized",
            "validation_trials": [],
        },
        "sources": sources,
        "parameter_provenance": provenance,
        "shipmmg_coordinate_convention": "enu",
        "shipmmg_rho_kg_m3": 1025.0,
        "shipmmg_x_R_over_Lpp": -0.5,
        "shipmmg_basic_params": basic,
        "shipmmg_maneuvering_params": maneuvering,
    }


def test_incomplete_example_template_is_blocked():
    report = validate_target_vessel_config(
        {
            "target_vessel": {"model_status": "unparameterized"},
            "shipmmg_basic_params": {},
            "shipmmg_maneuvering_params": {},
        }
    )

    assert report["status"] == "blocked"
    assert report["parameterization_ready"] is False
    assert report["physical_validation_ready"] is False
    assert any("L_pp is missing" in error for error in report["parameterization_errors"])


def test_complete_sourced_parameters_are_ready_for_smoke_but_not_physical_validation():
    report = validate_target_vessel_config(_complete_config())

    assert report["status"] == "parameterized_not_physically_validated"
    assert report["parameterization_ready"] is True
    assert report["physical_validation_ready"] is False
    assert report["pymaneuvering_shipmmg_pairing_compatible"] is True
    assert report["shipmmg_parameter_count"] == len(BASIC_REQUIRED) + len(MANEUVERING_REQUIRED)


def test_complete_numbers_without_parameter_provenance_are_blocked():
    config = _complete_config()
    config["parameter_provenance"] = {}

    report = validate_target_vessel_config(config)

    assert report["parameterization_ready"] is False
    assert any("parameter_provenance.shipmmg_basic_params.L_pp" in error
               for error in report["parameterization_errors"])


def test_provenance_must_reference_a_registered_source():
    config = _complete_config()
    config["parameter_provenance"]["shipmmg_basic_params.L_pp"]["source_id"] = "missing"

    report = validate_target_vessel_config(config)

    assert report["parameterization_ready"] is False
    assert any("must reference an existing source" in error
               for error in report["parameterization_errors"])


def test_rudder_arm_ratio_must_match_physical_x_r_and_lpp():
    config = _complete_config()
    config["shipmmg_basic_params"]["x_R"] = -42.0

    report = validate_target_vessel_config(config)

    assert report["parameterization_ready"] is False
    assert any("x_R is inconsistent" in error for error in report["parameterization_errors"])


def test_non_minus_half_rudder_arm_is_shipmmg_parameterizable_but_not_pair_compatible():
    config = _complete_config()
    config["shipmmg_x_R_over_Lpp"] = -0.42
    config["shipmmg_basic_params"]["x_R"] = -42.0
    config["parameter_provenance"]["shipmmg_x_R_over_Lpp"]["derivation"] = (
        "x_R divided by L_pp from rudder arrangement drawing"
    )

    report = validate_target_vessel_config(config)

    assert report["parameterization_ready"] is True
    assert report["pymaneuvering_shipmmg_pairing_compatible"] is False
    assert any("only supports x_R/Lpp=-0.5" in warning for warning in report["warnings"])


def test_physical_validation_requires_source_backed_straight_turning_and_zigzag_trials():
    config = _complete_config()
    config["target_vessel"]["model_status"] = "validated"
    config["target_vessel"]["validation_trials"] = [
        {
            "maneuver": maneuver,
            "source_id": "identification",
            "test_condition": "documented loading and speed",
            "data_reference": f"evidence/{maneuver}.csv",
        }
        for maneuver in ("straight", "turning_circle", "zigzag")
    ]
    # The identification source is not a model-test or sea-trial source.
    report = validate_target_vessel_config(config)

    assert report["parameterization_ready"] is True
    assert report["physical_validation_ready"] is False
    assert any("model_test or sea_trial" in error for error in report["validation_errors"])


def test_physical_validation_passes_only_with_three_experimental_maneuvers():
    config = _complete_config()
    config["sources"].append(
        {
            "id": "trials",
            "title": "Target vessel maneuvering trial data",
            "source_type": "sea_trial",
            "reference": "evidence/target_vessel_trials.zip",
        }
    )
    config["target_vessel"]["model_status"] = "validated"
    config["target_vessel"]["validation_trials"] = [
        {
            "maneuver": maneuver,
            "source_id": "trials",
            "test_condition": "documented loading and speed",
            "data_reference": f"target_vessel_trials/{maneuver}.csv",
        }
        for maneuver in ("straight", "turning_circle", "zigzag")
    ]

    report = validate_target_vessel_config(config)

    assert report["status"] == "validation_evidence_declared_review_required"
    assert report["parameterization_ready"] is True
    assert report["validation_evidence_declared"] is True
    assert report["physical_validation_ready"] is False
    assert report["physical_validation_review_required"] is True
    assert set(report["validated_maneuvers"]) == {"straight", "turning_circle", "zigzag"}
    assert any(
        "Independent technical review is required" in warning
        for warning in report["warnings"]
    )


def test_empirical_estimates_cannot_be_marked_physically_validated():
    config = _complete_config()
    config["target_vessel"]["model_status"] = "validated"
    config["parameter_provenance"]["shipmmg_basic_params.f_α"]["method"] = (
        "empirical_estimate"
    )
    config["target_vessel"]["validation_trials"] = [
        {
            "maneuver": maneuver,
            "source_id": "spec",
            "test_condition": "documented loading and speed",
            "data_reference": f"evidence/{maneuver}.csv",
        }
        for maneuver in ("straight", "turning_circle", "zigzag")
    ]
    config["sources"][0]["source_type"] = "sea_trial"

    report = validate_target_vessel_config(config)

    assert report["parameterization_ready"] is True
    assert report["physical_validation_ready"] is False
    assert report["empirical_estimate_count"] == 1
    assert any("empirical_estimate parameters remain" in error
               for error in report["validation_errors"])


def test_rejects_boolean_as_numeric_parameter():
    config = _complete_config()
    config["shipmmg_basic_params"]["L_pp"] = True

    report = validate_target_vessel_config(config)

    assert report["parameterization_ready"] is False
    assert any("L_pp must be a finite numeric value" in error
               for error in report["parameterization_errors"])


def test_model_scale_requires_an_explicit_scale_ratio():
    config = _complete_config()
    config["target_vessel"]["scale_basis"] = "model_scale"
    config["target_vessel"]["scale_to_full"] = None

    report = validate_target_vessel_config(config)

    assert report["parameterization_ready"] is False
    assert any("scale_to_full" in error for error in report["parameterization_errors"])



def test_malformed_unhashable_metadata_is_reported_without_crashing():
    config = _complete_config()
    config["target_vessel"]["model_status"] = ["validated"]
    config["target_vessel"]["scale_basis"] = ["full_scale"]
    config["shipmmg_coordinate_convention"] = ["enu"]

    report = validate_target_vessel_config(config)

    assert report["parameterization_ready"] is False
    assert any("scale_basis" in error for error in report["parameterization_errors"])
    assert any("coordinate_convention" in error for error in report["parameterization_errors"])
    assert any("model_status" in error for error in report["parameterization_errors"])



def test_checked_in_target_vessel_example_remains_intentionally_blocked():
    template_path = Path("configs/ship_parameters.example.yaml")
    config = yaml.safe_load(template_path.read_text(encoding="utf-8"))

    report = validate_target_vessel_config(config)

    assert report["status"] == "blocked"
    assert report["parameterization_ready"] is False
    assert report["physical_validation_ready"] is False
    assert report["target_vessel_id"] is None



def test_metadata_only_nonexistent_trial_references_never_certify_physical_validation():
    config = _complete_config()
    config["sources"].append(
        {
            "id": "trial_declaration",
            "title": "Declared but unavailable sea-trial files",
            "source_type": "sea_trial",
            "reference": "evidence/does-not-exist.zip",
        }
    )
    config["target_vessel"]["model_status"] = "validated"
    config["target_vessel"]["validation_trials"] = [
        {
            "maneuver": maneuver,
            "source_id": "trial_declaration",
            "test_condition": "declared condition only",
            "data_reference": f"does-not-exist/{maneuver}.csv",
        }
        for maneuver in ("straight", "turning_circle", "zigzag")
    ]

    report = validate_target_vessel_config(config)

    assert report["validation_evidence_declared"] is True
    assert report["physical_validation_ready"] is False
    assert report["status"] == "validation_evidence_declared_review_required"
