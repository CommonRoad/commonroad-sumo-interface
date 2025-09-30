from enum import Enum, auto
from pathlib import Path


class ResourceType(Enum):
    COMMONROAD_MAP = auto()
    """CommonRoad scenario without any dynamic obstacles, only a lanelet network."""

    COMMONROAD_TRAJECTORY_SCENARIO = auto()
    """CommonRoad scenario with dynamic obstacles and planning problems."""

    SUMO_MAP = auto()
    """SUMO project without """

    def get_scenario_path(self, scenario_name: str) -> Path:
        return self.get_folder() / f"{scenario_name}.xml"

    def get_folder(self) -> Path:
        if self == ResourceType.COMMONROAD_MAP:
            return Path(__file__).parent / "maps"
        elif self == ResourceType.COMMONROAD_TRAJECTORY_SCENARIO:
            return Path(__file__).parent / "trajectory_scenarios"
        elif self == ResourceType.SUMO_MAP:
            return Path(__file__).parent / "sumo_maps"
        else:
            raise ValueError(f"Invalid resource type {self}")
