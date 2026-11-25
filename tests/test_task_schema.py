import pytest
from pydantic import ValidationError

from shipnav.schemas.task import TaskConfig


def test_task_config_validates_required_goal():
    task = TaskConfig.model_validate(
        {
            "task_id": "demo-001",
            "goal": {"latitude_deg": 30.0, "longitude_deg": 122.0},
            "preference": "safety",
        }
    )
    assert task.version == 1
    assert task.preference == "safety"


def test_task_config_rejects_invalid_latitude():
    with pytest.raises(ValidationError):
        TaskConfig.model_validate(
            {
                "task_id": "demo-002",
                "goal": {"latitude_deg": 100.0, "longitude_deg": 122.0},
            }
        )
