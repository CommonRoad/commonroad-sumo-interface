import math


# trajectories for traci_tls
def traci_tls_ego_west_south(sumo_sim, step):
    """
        returns ego vehicle information for a simple straight trajectory, const. speed, not reacting on other vehicles
    """
    ego_vehicles = sumo_sim.get_ego_ids()
    ego_list = list(ego_vehicles.keys())
    ego1 = ego_list[0]  # cr id of first ego vehicle
    dt = sumo_sim.get_dt()

    init_x = 5
    init_y = 508.355
    v = 10
    accel = 0

    # turn right (right -> down)
    if step <= 51:
        x = init_x + step * (v * dt)
        y = 508.355
        ori = 0
    else:
        x = 508
        y = init_y - (step - 51) * (v / dt)
        ori = -0.5 * math.pi

    return [(ego1, [x, y], v, accel, ori)]
