from sumocr.sumo_config import DefaultConfig
from commonroad.common.util import Interval
from commonroad.scenario.obstacle import ObstacleType
from typing import List
import os


class Conf(DefaultConfig):
    logging_level = 'INFO'  # select DEBUG, INFO, WARNING, ERROR, CRITICAL

    # simulation
    dt = 0.1  # length of simulation step of the interface
    delta_steps = 1  # number of sub-steps simulated in SUMO during every dt
    presimulation_steps = 30  # number of time steps before simulation with ego vehicle starts
    simulation_steps = 100  # number of simulated (and synchronized) time steps
    with_sumo_gui = False

    scenario_name = 'a9'
    scenarios_path = os.path.dirname(__file__)

    # ego vehicle
    ego_veh_width = 2.0
    ego_veh_length = 5.0
    n_ego_vehicles: int = 0  # number of ego vehicles
    ego_ids: List[int] = []  # if desired ids of ego_vehicle known, specify here
    ego_start_time: int = 10
    departure_time_ego = 3  # desired departure time ego vehicle

    veh_per_second = 50  # number of vehicle departures per second
    departure_interval_vehicles = Interval(0, 30)  # Interval of departure times for vehicles
    n_vehicles_max: int = 30  # max. number of vehicles in route file
    max_veh_per_km: int = 50  # max. number of vehicles per km

    # probability distribution of different vehicle classes. Do not need to sum up to 1.
    veh_distribution = {
        ObstacleType.CAR: 4,
        ObstacleType.TRUCK: 1,
        ObstacleType.BUS: 1,
        ObstacleType.BICYCLE: 0,
        ObstacleType.PEDESTRIAN: 0
    }
