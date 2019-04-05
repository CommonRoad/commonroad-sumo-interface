import matplotlib
matplotlib.use('TkAgg')
import os
from pathConfig import *
from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.visualization.video import create_video, create_plot
from sumo2cr.deprecated.helpers_interface import dummy_planner

# load config file for scenario
# from scenarios.cross_example_map.scenario_config import Conf as conf
from scenarios.traci_tls.scenario_config import Conf as conf
dummy_mode = False  # enables dummy synchronization of ego vehicles without planner


sumo_sim = SumoSimulation()
sumo_sim._dummy_ego_simulation = dummy_mode
sumo_sim.initialize(conf)
isrunning = True

while isrunning:

    choice = input("Run next simulation(y)? Show scenario(d)? Net Only (r)? Video? (v) Stop simulation?(x)")
    if choice == 'y':
        if conf.command_line_input is True:
            number = input("What number of time steps? [1]")
            try:
                simulation_steps = int(number)
            except ValueError:
                simulation_steps = 1
        else:
            simulation_steps = conf.simulation_steps
        
        for i in range(simulation_steps):
            egos = sumo_sim.ego_vehicles
            cr_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step)
            if not dummy_mode:
                # plan trajectories for ego vehicles
                for id, ego_vehicle in egos.items():
                    current_state = ego_vehicle.current_state
                    ego_trajectory = dummy_planner(current_state, sumo_sim.dt) # works only for traci_tls scenario
                    ego_vehicle.add_planned_trajectory(ego_trajectory)
                sumo_sim.forward_ego_vehicles(egos)

            sumo_sim.simulate_step()
            
    elif choice == 'd':
        print(sumo_sim.current_time_step)
        print("\n")
        create_plot(sumo_sim, conf.scenario_name)

    elif choice == 'r':
        # os.system('opendrive2lanelet-gui '+ str(PROJECT_DIR)+ "sumo-interface/scenarios/"+ str(conf.scenario_name)+"/"+ str(conf.scenario_name)+".xodr")
        sumo_sim.print_lanelet_net(with_lane_id=True, with_succ_pred=True, with_adj=False, with_speed=False)

    elif choice == 'v':
        if conf.command_line_input is True:
            choice_vs = input("From which time step?")
            try:
                video_start = int(choice_vs)
            except ValueError:
                video_start = 1

            choice_ve = input("To which time step? (should not exceed the already simulated step)")
            try:
                video_end = int(choice_ve)
            except ValueError:
                video_end = 1
        else:
            video_start = conf.video_start
            video_end = conf.video_end

        create_video (sumo_sim, video_start, video_end, conf.scenario_name)

    elif choice == 'x':
        sumo_sim.stop()
        break
    else:
        print('Invalid entry. Please choose again.')