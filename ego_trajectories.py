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


def multiple_egos_cross2tls(sumo_sim, step):
    ego_vehicles = sumo_sim.get_ego_ids()
    ego_list = list(ego_vehicles.keys())

    lane_width = 6

    init_x1 = init_x2 = init_x3 = 1050
    init_y1 = init_y2 = init_y3 = 501.3

    if len(ego_vehicles) >= 1:
        ego1 = ego_list[0]
        x1 = init_x1
        y1 = init_y1
    if len(ego_vehicles) >= 2:
        ego2 = ego_list[1]
        x2 = init_x2
        y2 = init_y2
    if len(ego_vehicles) >= 3:
        ego3 = ego_list[2]
        x3 = init_x3
        y3 = init_y3

    v1=v2 = 6
    v3 = 4
    accel_1 = accel_2 = accel_3  = 0
    ori_1 = ori_2 = ori_3 = 0
    dt = sumo_sim.get_dt()


    depart1 = 0
    depart2 = 5
    depart3 = 10


    if step > depart3:
        x3 = init_x3 - (step-depart3) * (v3 * dt)
        if 850 < x3 < 900 or x3 < 700:
            y3 = init_y3 + lane_width
        elif 700 <= x3 <= 850:
            y3 = init_y3 + 2* lane_width
        else:
            y3 = init_y3


    if step > depart2:
        x2 = init_x2 - (step-depart2) * (v2 * dt)
        if 500 < x2 < 700:
            y2 = init_y2 + lane_width
        else:
            y2 = init_y2

    if step > depart1:
        x1 = init_x1 - (step-depart1) * (v1 * dt)
        if 500 < x1 < 900:
            y1 = init_y1 + lane_width

        else:
            y1 = init_y1

    if len(ego_vehicles) >= 3:
        return [(ego1, [x1, y1], v1, accel_1, ori_1), (ego2, [x2, y2], v2, accel_2, ori_2),
                (ego3, [x3, y3], v3, accel_3, ori_3)]
    elif len(ego_vehicles) >= 2:
        return [(ego1, [x1, y1], v1, accel_1, ori_1), (ego2, [x2, y2], v2, accel_2, ori_2)]

    elif len(ego_vehicles) >= 1:
        return [(ego1, [x1, y1], v1, accel_1, ori_1)]
    else:
        return []