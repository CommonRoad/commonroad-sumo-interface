from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Literal

import pytest
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.geometry.shape import Rectangle
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType

from commonroad_sumo.visualization.video import create_video_with_ego_vehicles

from tests.resources import ResourceType


class TestCreateVideoWithEgoVehicles:
    @pytest.mark.parametrize(
        "scenario_name",
        [
            "DEU_Hennigsdorf-16_6_T-1",
        ],
    )
    @pytest.mark.parametrize("follow_ego", [True, False])
    @pytest.mark.parametrize("video_file_type", ["mp4", "gif"])
    def test_successfully_creates_video_file(
        self,
        scenario_name: str,
        follow_ego: bool,
        video_file_type: Literal["mp4", "gif"],
    ) -> None:
        scenario_path = ResourceType.COMMONROAD_TRAJECTORY_SCENARIO.get_scenario_path(
            scenario_name
        )
        scenario, planning_problem_set = CommonRoadFileReader(scenario_path).open()
        ego_vehicle_obstacles = []
        for planning_problem in planning_problem_set.planning_problem_dict.values():
            ego_vehicle_obstacle = DynamicObstacle(
                obstacle_id=planning_problem.planning_problem_id,
                obstacle_type=ObstacleType.CAR,
                obstacle_shape=Rectangle(5, 2),
                initial_state=planning_problem.initial_state,
            )
            ego_vehicle_obstacles.append(ego_vehicle_obstacle)

        with TemporaryDirectory() as raw_temp_dir:
            temp_dir_path = Path(raw_temp_dir)
            video_file_path = create_video_with_ego_vehicles(
                temp_dir_path,
                scenario,
                ego_vehicle_obstacles,
                planning_problem_set,
                follow_ego,
                video_file_type,
            )

            assert video_file_path.suffix == f".{video_file_type}"
            assert video_file_path.exists()
            assert video_file_path.stat().st_size > 0
