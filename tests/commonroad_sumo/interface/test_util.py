import pytest
from commonroad.scenario.obstacle import ObstacleType

from commonroad_sumo.interface.util import (
    cr_obstacle_type_to_sumo_vehicle_class,
    sumo_vehicle_class_to_cr_obstacle_type,
)


def test_obstacle_type_conversion():
    for obstacle_type in ObstacleType:
        vehicle_class = cr_obstacle_type_to_sumo_vehicle_class(obstacle_type)
        sumo_vehicle_class_to_cr_obstacle_type(vehicle_class)

    with pytest.raises(ValueError):
        cr_obstacle_type_to_sumo_vehicle_class("invalidObstacleTypeXYZ")

    with pytest.raises(ValueError):
        sumo_vehicle_class_to_cr_obstacle_type("invalidVehicleClassXYZ")
