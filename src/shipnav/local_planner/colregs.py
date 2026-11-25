from enum import StrEnum


class EncounterType(StrEnum):
    HEAD_ON = "head_on"
    CROSSING_GIVE_WAY = "crossing_give_way"
    CROSSING_STAND_ON = "crossing_stand_on"
    OVERTAKING = "overtaking"
    NONE = "none"
    UNCLASSIFIED = "unclassified"


def classify_encounter(*args, **kwargs) -> EncounterType:
    """Placeholder for COLREGs encounter classification.

    Do not implement bearing thresholds until the selected simulator's heading,
    bearing, and course conventions are fixed and test scenarios are specified.
    """
    raise NotImplementedError(
        "COLREGs encounter classification will be added after coordinate conventions "
        "and the chosen source implementation are verified."
    )
