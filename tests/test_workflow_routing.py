from shipnav.agents.workflow import route_after_global, route_after_local, route_after_task


def test_local_routing_stops_after_iteration_limit():
    assert route_after_local(
        {"replanning_action": "continue_local_avoidance", "local_iteration": 3},
        max_local_iterations=3,
    ) == "done"


def test_global_replan_route():
    assert route_after_local({"replanning_action": "global_replan"}) == "global_replan"


def test_task_and_global_errors_terminate_workflow():
    assert route_after_task({"errors": ["invalid task"]}) == "done"
    assert route_after_task({"errors": []}) == "global"
    assert route_after_global({"errors": ["no path"]}) == "done"
    assert route_after_global({"errors": []}) == "local"
