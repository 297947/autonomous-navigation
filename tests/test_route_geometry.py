import math

import pytest

shapely = pytest.importorskip("shapely")
from shapely.geometry import box

from shipnav.global_planner.route_geometry import (
    build_clearance_aware_navigation_graph,
    clearance_risk_penalty,
    optimize_heading_route,
    route_geometry_metrics,
)


def test_clearance_penalty_is_zero_at_target_and_monotonic_below_target():
    assert clearance_risk_penalty(
        100.0, 150.0, target_clearance_m=150.0, weight=2.0
    ) == pytest.approx(0.0)
    near = clearance_risk_penalty(
        100.0, 100.0, target_clearance_m=150.0, weight=2.0
    )
    far = clearance_risk_penalty(
        100.0, 50.0, target_clearance_m=150.0, weight=2.0
    )
    assert 0.0 < near < far


@pytest.mark.parametrize(
    "values",
    [
        (-1.0, 10.0, 100.0, 1.0),
        (10.0, -1.0, 100.0, 1.0),
        (10.0, 10.0, 0.0, 1.0),
        (10.0, 10.0, 100.0, -1.0),
        (math.inf, 10.0, 100.0, 1.0),
    ],
)
def test_clearance_penalty_rejects_invalid_inputs(values):
    with pytest.raises(ValueError):
        clearance_risk_penalty(
            values[0],
            values[1],
            target_clearance_m=values[2],
            weight=values[3],
        )


def test_route_geometry_metrics_report_length_and_course_changes():
    metrics = route_geometry_metrics(
        [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)],
        initial_heading_rad=0.0,
    )
    assert metrics["length_m"] == pytest.approx(20.0)
    assert metrics["internal_total_turn_deg"] == pytest.approx(90.0)
    assert metrics["internal_turn_count"] == 1
    assert metrics["max_internal_turn_deg"] == pytest.approx(90.0)
    assert metrics["initial_heading_change_deg"] == pytest.approx(90.0)


def test_clearance_aware_graph_and_heading_astar_return_safe_loopless_route():
    safe = box(0.0, 0.0, 100.0, 100.0)
    occupancy = [[False] * 10 for _ in range(10)]
    graph = build_clearance_aware_navigation_graph(
        occupancy,
        resolution_m=10.0,
        origin_x_m=0.0,
        origin_y_m=0.0,
        navigable_geometry=safe,
        target_clearance_m=30.0,
        clearance_weight=1.0,
    )
    route = optimize_heading_route(
        graph,
        (1, 1),
        (8, 8),
        initial_heading_rad=math.pi / 4.0,
        max_heading_change_rad=math.pi / 4.0,
        turn_penalty_per_rad_m=10.0,
        heading_bins=16,
    )
    assert route[0] == (1, 1)
    assert route[-1] == (8, 8)
    assert len(route) == len(set(route))
    assert all(graph.has_edge(first, second) for first, second in zip(route, route[1:]))
