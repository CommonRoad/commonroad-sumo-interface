"""
Minimal example, plugging in of trajectory planner required.
"""
from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.visualization.video import create_video
from scenarios.cross_example_map.scenario_config import Conf as conf

sumo_sim = SumoSimulation()
sumo_sim.initialize(conf)

for t in range(conf.simulation_steps):
    ego_vehicles = sumo_sim.ego_vehicles
    commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step)

    # plan trajectories for all ego vehicles
    for id, ego_vehicle in ego_vehicles.items():
        current_state = ego_vehicle.current_state
        #ego_trajectory =  # trajectory_planner(current_state) # provide trajectory as List[State]
        ego_vehicle.add_planned_trajectory(ego_trajectory)

    sumo_sim.simulate_step()

create_video(sumo_sim, conf.video_start, conf.video_end)
