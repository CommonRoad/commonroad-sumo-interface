from sumocr.sumo_config import DefaultConfig
from commonroad.common.util import Interval
from commonroad.scenario.obstacle import ObstacleType
from typing import List
import os


class Conf(DefaultConfig):
    # logging level for logging module
    logging_level = 'INFO'  # select DEBUG, INFO, WARNING, ERROR, CRITICAL

    # simulation
    dt = 0.1  # length of simulation step
    delta_steps = 1  # number of substeps simulated in SUMO during every dt
    presimulation_steps = 60
    simulation_steps = 180

    scenario_name = 'garching'
    scenarios_path = os.path.dirname(__file__)

    # ego vehicle
    ego_id = 4444
    n_ego_vehicles: int = 0
    ego_ids: List[int] = []
    ego_start_time: int = 10
    departure_time_ego = 3

    # sumo traffic generation
    veh_per_second = 50
    departure_interval_vehicles = Interval(0, 30)
    n_vehicles_max: int = 30
    max_veh_per_km: int = 70

    random_seed = 1234

    # vehicles are deleted from final scenario if not within sensor_range once
    sensor_range = 60

    # other vehicles size bound (values are sampled from normal distribution within bounds)
    vehicle_length_interval = 0.4
    vehicle_width_interval = 0.2

    # probability distribution of different vehicle classes. Do not need to sum up to 1.
    veh_distribution = {
        ObstacleType.CAR: 4,
        ObstacleType.TRUCK: 1,
        ObstacleType.BUS: 0.3,
        ObstacleType.BICYCLE: 1,
        ObstacleType.PEDESTRIAN: 0
    }
