import random
import numpy as np
import traci
import copy
from typing import List
from commonroad.scenario.trajectory import State, Trajectory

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
        <vType id="typeWE" accel="4.0" decel="4.5" sigma="0.5" length="5" minGap="2.5" maxSpeed="16.67" guiShape="passenger" lcStrategic="2.0"/>
        <vType id="typeNS" accel="4.0" decel="4.5" sigma="0.5" length="5.5" minGap="3" maxSpeed="25" guiShape="bus" lcStrategic="2.0"/>
        <vType id="typeEgo" accel="0.0" decel="0.0" sigma="0.0" length="5.5" minGap="2" maxSpeed="0" guiShape="bus/flexible"/>
        <route id="3000" edges="51o 1i 2o 52i" />
        <route id="2000" edges="52o 2i 1o 51i" />
        <route id="1000" edges="4i 3o 53i" />
        <route id="4000" edges="53o 3i 4o 54i" />
        <route id="5000" edges="51o 1i 3o 53i" />""", file=routes)
        vehnr = 0

        print('<vehicle id="ego%i" type="typeEgo" route="5000" depart="%i" color="1,1,0" />' % (10, 0), file=routes)
        vehnr += 1
        for i in range(num_timesteps):
            for j in range(1):
                if random.uniform(0, 1) < pwe:
                    # 'straight' route from left to right
                    print('    <vehicle id="3000%i" type="typeWE" route="1000" depart="%i" departLane="free" lcStrategic="2.0"/>' % (vehnr, i),
                          file=routes)
                    vehnr += 1
                if random.uniform(0, 1) < pew:
                    print('    <vehicle id="2000%i" type="typeWE" route="1000" depart="%i" departLane="free" lcStrategic="2.0"/>' % (vehnr, i),
                          file=routes)
                    vehnr += 1
                if random.uniform(0, 1) < pns:
                    print('    <vehicle id="1000%i" type="typeNS" route="1000" depart="%i" departLane="free" lcStrategic="2.0" color="1,0,0"/>' % (
                        vehnr, i), file=routes)
                    vehnr += 1
                if random.uniform(0, 1) < psn:
                    print(
                        '    <vehicle id="4000%i" type="typeNS" route="1000" depart="%i" departLane="free" lcStrategic="2.0" color="0,1,0"/>' % (vehnr, i),
                        file=routes)
                    vehnr += 1
                if random.uniform(0, 1) < pr:
                    print('    <vehicle id="5000%i" type="typeWE" route="1000" depart="%i" departLane="free" lcStrategic="2.0"/>' % (vehnr, i),
                          file=routes)
                    vehnr += 1

        print("</routes>", file=routes)


def dummy_planner(initial_state, dt) -> List[State]:
    """ returns ego vehicle information for a simple straight trajectory for the scenario traci_tls """
    #init_x = 5
    #init_y = 508.355
    #v = 10
    #accel = 0
    
    ###Andong: newly created for demo in SUMO paper
    # if initial_state.time_step == 1:
    init_x = 505.0
    init_y = 990.0
    # else:
    #     init_x = initial_state.position[0]
    #     init_y = initial_state.position[1]

    #v = 10
    v = 9
    v2 = 5
    accel = -2.9
    accel2= 1.3
    ori = np.deg2rad(-90.0)
    x = init_x
    step0=0
    step1=60
    step2=73

    state_list = []
    for step in range(initial_state.time_step+1,initial_state.time_step+10):
        state_tmp: State = copy.deepcopy(initial_state)
        if step > step0:
            y = init_y - v * (step-step0)*dt
            v_tmp = v
        else:
            y = init_y
            v_tmp = v

        # if step > step1:
        #     y = y - accel/2 * ((step-step1)*dt)**2
        #     v_tmp = v_tmp - accel * (step-step1)*dt
        #     if step < step2:
        #         x = x - accel2/2 * ((step-step1)*dt)**2
        #         ori = np.arctan2(-(v-accel*(step-step1)*dt),-accel2 * ((step-step1)*dt))
        #     else:
        #         x = x + accel2 / 2 * ((step - step2) * dt) ** 2 - accel2/2 * ((step2-step1)*dt)**2
        #         ori = np.arctan2(-(v-accel*(step-step1)*dt),accel2 * ((step-step2)*dt) - accel2 * ((step2-step1)*dt))

        state_tmp.time_step = step
        state_tmp.position = np.array([x,y])
        state_tmp.orientation = ori
        state_tmp.velocity = v_tmp
        state_list.append(state_tmp)

    return state_list


# def control_traffic_light(junction_id):
#     """
#     Controls traffic lights at junctions with an induction loop so that vehicles do not queue up. Write your own
#     control strategy here. This implementation is written for the scenario traci_tls.
#     :param junction_id: Junction where traffic light state should be changed
#     :return:
#     """
#     tl_state = 2
#     lane_id = "0"
#     traci.trafficlight.setPhase(junction_id, 2)
#     if traci.trafficlight.getPhase(junction_id) == tl_state:
#         # we are not already switching
#
#         # if you have a lane detector, you can use inductionloop
#         if traci.inductionloop.getLastStepVehicleNumber(lane_id) > 0:
#             # there is a vehicle from the north, switch
#             traci.trafficlight.setPhase(junction_id, 3)
#         elif traci.inductionloop.getLastStepVehicleNumber("1") > 0:
#             traci.trafficlight.setPhase(junction_id, 3)
#         else:
#             # otherwise try to keep green for EW
#             traci.trafficlight.setPhase(junction_id, 2)

