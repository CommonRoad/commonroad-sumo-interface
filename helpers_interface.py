import math
import random

import traci


def generate_routefile(num_timesteps, route_file):
    """
    Generates a randomized routefile for the example scenario 'traci_tls' from the tutorial folder.

    This method has to be written by the user of the interface s.t. a valid routefile is written. The routefile has to
    contain all vehicles, the ego vehicles included.

    Ego vehicles must have a valid vehicle type (vType) and a valid route. Nevertheless, vType arguments maxSpeed and
    accel will be ignored during the sumo simulation, as the simulated positions, speeds and accelerations are over-
    written by the calculated ego trajectory.
    Sumo expects the ego vehicles to follow the given route and plans the trajectories of other vehicles based on this.
    Nevertheless, ego_vehicles can leave this route.
    The id of ego vehicles has to start with 'ego'.

    :param num_timesteps:
    :param route_file:
    :return:
    """
    random.seed(42)  # make tests reproducible
    # demand per second from different directions
    pr = 0.9
    psn = 0.8
    pns = 0.6
    pew = 0.5
    pwe = 0.4

    with open(route_file, "w") as routes:
        print("""<routes>
        <vType id="typeWE" accel="0.8" decel="4.5" sigma="0.5" length="5" minGap="2.5" maxSpeed="16.67" guiShape="passenger"/>
        <vType id="typeNS" accel="0.8" decel="4.5" sigma="0.5" length="7" minGap="3" maxSpeed="25" guiShape="bus"/>
        <vType id="typeEgo" accel="0.0" decel="0.0" sigma="0.0" length="3" minGap="2" maxSpeed="0" guiShape="bus/flexible"/>
        <route id="3000" edges="51o 1i 2o 52i" />
        <route id="2000" edges="52o 2i 1o 51i" />
        <route id="1000" edges="54o 4i 3o 53i" />
        <route id="4000" edges="53o 3i 4o 54i" />
        <route id="5000" edges="51o 1i 3o 53i" />""", file=routes)
        vehnr = 0

        print('<vehicle id="ego%i" type="typeEgo" route="5000" depart="%i" color="1,1,0" />' % (10, 0), file=routes)
        vehnr += 1
        for i in range(num_timesteps):
            if random.uniform(0, 1) < pwe:
                # 'straight' route from left to right
                print('    <vehicle id="3000%i" type="typeWE" route="3000" depart="%i" />' % (vehnr, i),
                      file=routes)
                vehnr += 1
            if random.uniform(0, 1) < pew:
                print('    <vehicle id="2000%i" type="typeWE" route="2000" depart="%i" />' % (vehnr, i),
                      file=routes)
                vehnr += 1
            if random.uniform(0, 1) < pns:
                print('    <vehicle id="1000%i" type="typeNS" route="1000" depart="%i" color="1,0,0"/>' % (
                    vehnr, i), file=routes)
                vehnr += 1
            if random.uniform(0, 1) < psn:
                print(
                    '    <vehicle id="4000%i" type="typeNS" route="4000" depart="%i" color="0,1,0"/>' % (vehnr, i),
                    file=routes)
                vehnr += 1
            if random.uniform(0, 1) < pr:
                print('    <vehicle id="5000%i" type="typeWE" route="5000" depart="%i" />' % (vehnr, i),
                      file=routes)
                vehnr += 1

        print("</routes>", file=routes)


def simple_ego_trajectory(sumo_sim, step):
    """ returns ego vehicle information for a simple straight trajectory for the scenario traci_tls """
    ego_vehicles = sumo_sim.get_ego_ids()
    ego_list = list(ego_vehicles.keys())
    ego1 = ego_list[0]  # cr id of first ego vehicle
    dt = sumo_sim.get_dt()

    #init_x = 5
    #init_y = 508.355
    #v = 10
    #accel = 0
    
    ###Andong: newly created for demo in SUMO paper
    init_x = 123
    init_y = 508.355
    #v = 10
    v = 14
    v2 = 10
    accel = 0

    if step>=0 and step < 10:
        x = init_x + v * step * dt
        y = 508.355
        ori = 0

    if step>=10 and step <= 45:
        x = 151 + v* (step-10)*dt - 0.5*2*(step-10)*dt*(step-10)*dt 
        y = 508.355
        ori = 0

    if step > 45 and step <= 230:
        x = 200 
        y = 508.355
        ori = 0
    if step>230 and step<300:
        x = 200 + (step-230) * dt * v2 
        y = 508.355
        ori = 0
    if step>300:
        x = 200 + 70 * dt * v2 
        y = 508.355
        ori = 0
    ###Change_end



    """
    # turn right (right -> down)
    if step <= 51:
        x = init_x + step * (v / dt)
        y = 508.355
        ori = 0
    else:
        x = 508
        y = init_y - (step - 51) * (v / dt)
        ori = -0.5 * math.pi
    """
    return [(ego1, [x, y], v, accel, ori)]
    

def control_traffic_light(junction_id):
    """
    Controls traffic lights at junctions with an induction loop so that vehicles do not queue up. Write your own
    control strategy here. This implementation is written for the scenario traci_tls.
    :param junction_id: Junction where traffic light state should be changed
    :return:
    """
    tl_state = 2
    lane_id = "0"
    traci.trafficlight.setPhase(junction_id, 2)
    if traci.trafficlight.getPhase(junction_id) == tl_state:
        # we are not already switching

        # if you have a lane detector, you can use inductionloop
        if traci.inductionloop.getLastStepVehicleNumber(lane_id) > 0:
            # there is a vehicle from the north, switch
            traci.trafficlight.setPhase(junction_id, 3)
        elif traci.inductionloop.getLastStepVehicleNumber("1") > 0:
            traci.trafficlight.setPhase(junction_id, 3)
        else:
            # otherwise try to keep green for EW
            traci.trafficlight.setPhase(junction_id, 2)