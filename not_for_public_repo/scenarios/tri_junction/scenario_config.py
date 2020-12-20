from sumocr.sumo_config import DefaultConfig
from typing import List
import os


class Conf(DefaultConfig):
    #simulation
    dt = 0.1  # length of simulation step
    delta_steps = 1  # number of substeps simulated in SUMO during every dt
    simulation_steps = 200

    # plotting
    video_start = 1
    video_end = simulation_steps
    scenario_name = 'tri_junction'
    scenarios_path = os.path.dirname(__file__)
    center_ego_vehicle = False

    # ego vehicle
    presimulation_steps = 105
    ego_veh_width = 1.8
    ego_veh_length = 4.5
    ego_start_time = 10

    # ego vehicle
    ego_id = 4444
    n_ego_vehicles: int = 0
    ego_ids: List[int] = []
    ego_start_time: int = 10
    departure_time_ego = 3
