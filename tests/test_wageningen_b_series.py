import pytest

from shipnav.ship_model.wageningen_b_series import (
    DEFAULT_J_DOMAIN,
    WageningenBSeriesGeometry,
    build_open_water_polynomial,
    evaluate_ittc_1978_propeller_correction,
    evaluate_wageningen_b_series,
    evaluate_wageningen_b_series_full_scale,
    load_wageningen_b_series_coefficients,
)


def test_public_wageningen_b_series_dataset_has_39_kt_and_47_kq_terms():
    coefficients = load_wageningen_b_series_coefficients()

    assert len(coefficients.kt_terms) == 39
    assert len(coefficients.kq_terms) == 47
    assert coefficients.reynolds_number == 2.0e6
    assert coefficients.kt_terms[0].coefficient == pytest.approx(0.00880496)
    assert coefficients.kt_terms[-1].coefficient == pytest.approx(-0.00146564)
    assert coefficients.kq_terms[0].coefficient == pytest.approx(0.00379368)
    assert coefficients.kq_terms[-1].coefficient == pytest.approx(0.0000554194)


def test_b4_70_p_over_d_1_at_j_05_matches_published_polynomial_evaluation():
    geometry = WageningenBSeriesGeometry(
        blade_count=4,
        pitch_diameter_ratio=1.0,
        expanded_area_ratio=0.70,
    )

    point = evaluate_wageningen_b_series(0.5, geometry)

    assert point.kt == pytest.approx(0.271032648635, abs=1e-12)
    assert point.kq == pytest.approx(0.043432623827, abs=1e-12)
    assert point.efficiency == pytest.approx(0.496587380276, abs=1e-12)
    assert point.loaded_ahead_condition is True
    assert point.scale_basis == "model_reference_Re_2e6"


def test_b_series_polynomial_is_exactly_equivalent_to_direct_39_47_term_sum():
    geometry = WageningenBSeriesGeometry(4, 1.0, 0.70)
    curve = build_open_water_polynomial(geometry)

    assert curve.j_min == DEFAULT_J_DOMAIN[0]
    assert curve.j_max == DEFAULT_J_DOMAIN[1]
    for advance_ratio in (0.0, 0.1, 0.5, 0.9, 1.2, 1.5):
        direct = evaluate_wageningen_b_series(advance_ratio, geometry)
        polynomial = curve.evaluate(advance_ratio)
        assert polynomial[0] == pytest.approx(direct.kt, abs=1e-12)
        assert polynomial[1] == pytest.approx(direct.kq, abs=1e-12)


def test_ittc_1978_correction_reproduces_holtrop_mennen_example_terms():
    geometry = WageningenBSeriesGeometry(
        blade_count=4,
        pitch_diameter_ratio=1.037,
        expanded_area_ratio=0.7393,
    )

    correction = evaluate_ittc_1978_propeller_correction(
        geometry,
        diameter_m=8.0,
        blade_roughness_m=30.0e-6,
    )

    assert correction.chord_at_075R_m == pytest.approx(3.065, abs=5e-4)
    assert correction.thickness_to_chord_ratio == pytest.approx(0.03524, abs=2e-5)
    assert correction.drag_coefficient_increment == pytest.approx(0.000956, abs=2e-6)
    assert correction.delta_kt > 0.0
    assert correction.delta_kq < 0.0


def test_full_scale_evaluator_applies_ittc_correction_with_expected_signs():
    geometry = WageningenBSeriesGeometry(4, 1.0, 0.70)
    model_point = evaluate_wageningen_b_series(0.5, geometry)
    full_scale_point, correction = evaluate_wageningen_b_series_full_scale(
        0.5,
        geometry,
        diameter_m=1.456,
    )

    assert full_scale_point.kt == pytest.approx(
        model_point.kt + correction.delta_kt
    )
    assert full_scale_point.kq == pytest.approx(
        model_point.kq + correction.delta_kq
    )
    assert full_scale_point.kt > model_point.kt
    assert full_scale_point.kq < model_point.kq
    assert full_scale_point.scale_basis == "full_scale_ittc_1978_section_drag_corrected"


def test_full_scale_polynomial_is_available_only_with_explicit_diameter():
    geometry = WageningenBSeriesGeometry(4, 1.0, 0.70)

    with pytest.raises(ValueError, match="diameter_m is required"):
        build_open_water_polynomial(
            geometry,
            apply_full_scale_correction=True,
        )

    corrected = build_open_water_polynomial(
        geometry,
        diameter_m=1.456,
        apply_full_scale_correction=True,
    )
    base = build_open_water_polynomial(geometry)

    assert "ITTC78" in corrected.curve_id
    assert corrected.kt_coefficients[0] > base.kt_coefficients[0]
    assert corrected.kq_coefficients[0] < base.kq_coefficients[0]
    assert corrected.kt_coefficients[1:] == pytest.approx(base.kt_coefficients[1:])
    assert corrected.kq_coefficients[1:] == pytest.approx(base.kq_coefficients[1:])


@pytest.mark.parametrize(
    ("blade_count", "pitch_diameter_ratio", "expanded_area_ratio"),
    (
        (1, 1.0, 0.7),
        (8, 1.0, 0.7),
        (4, 1.5, 0.7),
        (4, 1.0, 0.2),
    ),
)
def test_b_series_geometry_rejects_values_outside_published_family(
    blade_count,
    pitch_diameter_ratio,
    expanded_area_ratio,
):
    with pytest.raises(ValueError):
        WageningenBSeriesGeometry(
            blade_count=blade_count,
            pitch_diameter_ratio=pitch_diameter_ratio,
            expanded_area_ratio=expanded_area_ratio,
        ).validate()


def test_b_series_advance_ratio_is_checked_against_domain():
    geometry = WageningenBSeriesGeometry(4, 1.0, 0.7)

    with pytest.raises(ValueError, match="advance_ratio"):
        evaluate_wageningen_b_series(1.6, geometry)
