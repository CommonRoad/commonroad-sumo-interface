from sumo2cr.sumo_config import DefaultConfig


class Conf(DefaultConfig):
    #simulation
    dt = 0.1 # length of simulation step
    delta_steps = 1 # number of substeps simulated in SUMO during every dt
    simulation_steps = 40

    # plotting
    video_start = 1
    video_end = simulation_steps
    scenario_name = 'tri_junction'
    center_ego_vehicle = False

    # ego vehicle
    presimulation_steps = 105
    ego_veh_width = 1.8
    ego_veh_length = 4.5
