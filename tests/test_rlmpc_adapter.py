
import importlib.util

import pytest

from shipnav.local_planner.rlmpc_adapter import create_rlmpc_colav_baseline


def test_rlmpc_factory_reports_isolated_dependency_when_not_installed():
    if importlib.util.find_spec("rlmpc") is not None:
        pytest.skip("RLMPC is installed; this test only checks the missing-dependency branch.")
    with pytest.raises(RuntimeError, match="isolated upstream project"):
        create_rlmpc_colav_baseline()
