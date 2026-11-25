import numpy as np
import pytest

from shipnav.agents.global_agent import GlobalPlanningAgent
from shipnav.agents.local_agent import LocalAvoidanceAgent
from shipnav.schemas.navigation import PathCandidate, ShipState, Waypoint2D


class FakeICOLAV:
    def __init__(self):
        self.received = None

    def plan(self, **kwargs):
        self.received = kwargs
        return np.zeros((9, 5), dtype=float)


def test_global_agent_creates_structured_candidates():
    import networkx as nx

    graph = nx.DiGraph()
    graph.add_edge((0.0, 0.0), (1.0, 0.0), cost=1.0)
    graph.add_edge((1.0, 0.0), (2.0, 0.0), cost=1.0)
    agent = GlobalPlanningAgent(graph=graph, candidate_count=2)
    result = agent({"start_node": (0.0, 0.0), "goal_node": (2.0, 0.0)})
    assert result["errors"] == []
    assert result["selected_route"].waypoints[0] == Waypoint2D(x_m=0.0, y_m=0.0)
    assert result["selected_route"].geometric_cost == pytest.approx(2.0)


def test_local_agent_calls_icolav_with_ne_waypoints_and_speed():
    planner = FakeICOLAV()
    agent = LocalAvoidanceAgent(planner=planner)
    route = PathCandidate(
        candidate_id="r1",
        waypoints=[
            Waypoint2D(x_m=100.0, y_m=200.0),
            Waypoint2D(x_m=110.0, y_m=210.0),
        ],
        geometric_cost=14.14,
        reference_speeds_mps=[5.0, 5.0],
    )
    state = {
        "ship_state": ShipState(
            x_m=100.0, y_m=200.0, heading_rad=np.pi / 2,
            surge_mps=5.0, sway_mps=0.1, yaw_rate_radps=0.01,
        ),
        "selected_route": route,
        "colav_context": {"do_list": []},
    }
    result = agent(state)
    assert result["local_colav_plan"].shape == (9, 5)
    assert result["local_plan_status"] == "candidate_unverified"
    assert result["local_iteration"] == 1
    assert planner.received["waypoints"].tolist() == [[200.0, 210.0], [100.0, 110.0]]
    assert planner.received["speed_plan"].tolist() == [5.0, 5.0]
    assert planner.received["ownship_state"].tolist() == pytest.approx(
        [200.0, 100.0, 0.0, 5.0, -0.1, -0.01]
    )


def test_local_agent_requires_speed_profile_or_default():
    agent = LocalAvoidanceAgent(planner=FakeICOLAV())
    route = PathCandidate(
        candidate_id="r2",
        waypoints=[Waypoint2D(x_m=0, y_m=0), Waypoint2D(x_m=1, y_m=1)],
        geometric_cost=1.4,
    )
    result = agent({
        "ship_state": ShipState(
            x_m=0, y_m=0, heading_rad=0, surge_mps=1, sway_mps=0, yaw_rate_radps=0
        ),
        "selected_route": route,
    })
    assert result["errors"]


def test_global_agent_uses_heading_constrained_search_when_configured():
    import math
    import networkx as nx

    graph = nx.DiGraph()
    graph.add_edge((0.0, 0.0), (1.0, 0.0), cost=1.0)
    graph.add_edge((1.0, 0.0), (1.0, 1.0), cost=1.0)
    agent = GlobalPlanningAgent(
        graph=graph,
        candidate_count=3,
        heading_bins_rad=[0.0, math.pi / 2],
        max_heading_change_rad=math.pi / 2,
        initial_heading_rad=0.0,
    )
    result = agent({"start_node": (0.0, 0.0), "goal_node": (1.0, 1.0)})
    assert result["errors"] == []
    assert result["selected_route"].metadata["heading_constrained"] is True
    assert result["selected_route"].geometric_cost == pytest.approx(2.0)
