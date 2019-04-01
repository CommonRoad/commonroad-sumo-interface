import os
import matplotlib.pyplot as plt
import matplotlib.animation as manimation

from commonroad.visualization.draw_dispatch_cr import draw_object
from sumo_simulation import SumoSimulation
from sumo_simulation_helper import get_route_files
from pathConfig import *
from helpers_interface import *
###NEW
from sumo_roadnet import RoadConverter
from params import * # to create video
###NEW


from commonroad.common.file_reader import CommonRoadFileReader
"""
cr = CommonRoadFileReader(
     '/home/tad/Desktop/COmmon_Road/sumo-interface/scenarios/Bologna_ringway/bolognaringway_cr.xml')

lanelet_network = cr.open_lanelet_network()

###NEW:
net_file = os.path.join(PROJECT_DIR, '/home/tad/Desktop/COmmon_Road/sumo-interface/scenarios'
                                     '/traci_tls/cross.net.xml')

road_converter = RoadConverter(net_file)
lanelet_network  = road_converter.get_lanelet_net()
###NEW_END
"""

# plt.figure()
# draw_object(lanelet_network)
# plt.gca().set_aspect('equal')
# plt.autoscale()
# plt.show()

# sumo_config_file = os.path.join(PROJECT_DIR, 'sumo-interface/scenarios/sumolympics/sumolympics.sumocfg')
###sumo_config_file = os.path.join(PROJECT_DIR, 'sumo-interface/scenarios/Bologna_ringway/bolognaringway.sumo.cfg')
sumo_config_file = os.path.join(PROJECT_DIR, 'sumo-interface/scenarios/traci_tls/cross.sumocfg')

dt = 0.1                         # length of time step in seconds

# If no routefile is existent, you could create a routefile, you could generate one by adopting and calling the method
# 'generate_routefile'.
last_time_vehicle_spawn = 125     # parameter for generation of routefile
route_files = get_route_files(sumo_config_file)

# route_file = None
if route_files:
    route_file = route_files[0]
if not os.path.isfile(route_file):
    raise FileNotFoundError(route_file)

sumo_sim = SumoSimulation(
    simulation_file=sumo_config_file,
    dt=dt
)
# generate_routefile(last_time_vehicle_spawn, route_file)
###Andong: deleted input in init. Why should lanelet network be explicitly given? 
sumo_sim.initialize()#commonroad_lanelet_network=lanelet_network) 


isrunning = True
while isrunning:
    choice = input("Run next simulation step(y)? Show scenario(d)? Net Only (r)? Video? (v) Stop simulation?(x)")
    sumo_sim.next_step()
    sumo_sim.commonroad_scenario_at_time_step(sumo_sim._current_time_step)
    if choice == 'y':
        number = input("What number of time steps? [1]")
        try:
            num = int(number)
        except ValueError:
            num = 1
        for i in range(num):
            # all_traffic_participants = sumo_sim.get_all_traffic_participants()
            egos = sumo_sim.get_all_ego_vehicles()
            # egos = [all_traffic_participants[0]]
            # if you want e.g. to control the traffic light you can send additional TraCI commands
            # control_traffic_light('0')
            current_step = sumo_sim.current_time_step()
            ego_trajectories = simple_ego_trajectory(sumo_sim, current_step)
            # cr_scenario = sumo_sim.next_step()
            sumo_sim.forward_ego(ego_trajectories)
            cr_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim._current_time_step) ##Andong: update the scenario according to sumo
            sumo_sim.next_step() ##update in sumo, current timestep +1

    elif choice == 'd':
        print(sumo_sim._current_time_step)
        print("\n")
        plt.figure(figsize=(25, 10))
        draw_params = {'scenario': {'dynamic_obstacle': {'occupancy': {'draw_occupancies': 1}}}}
        draw_object(sumo_sim.commonroad_scenario_at_time_step(sumo_sim._current_time_step),
                    draw_params=draw_params)
        plt.autoscale()
        plt.gca().set_aspect('equal')
        plt.show()
    elif choice == 'r':
        sumo_sim.print_lanelet_net(with_lane_id=True, with_succ_pred=True, with_adj=False, with_speed=False)
    elif choice == 'v':
        ###Andong: choose desired simulation time steps for video
        choice_v = input("What number of time steps? (Starting from current time step" + str(sumo_sim._current_time_step) + ")")
        try:
            video_steps = int(choice_v)
        except ValueError:
            video_steps = 1
        ###change_end

        # Prerequisite: 'ffmpeg' must be installed and its path has to be written to FFMPEG_PATH in pathConfig.py
        ###Andong: set fps
        chosen_sumo_delay = 100  # in ms take probably 100 ms in combi with 0.4, 250 steps good; departs: 0,5,10
        frames_per_second = 1000 / chosen_sumo_delay
        ###change_end

        plt.rcParams['animation.ffmpeg_path'] = FFMPEG_PATH
        FFMpegWriter = manimation.writers['ffmpeg']
        metadata = dict(title='Simulation Movie')
        writer = FFMpegWriter(fps=frames_per_second, metadata=metadata)
        
        fig = plt.figure(figsize=(25, 10))

        with writer.saving(fig, "videos/simulation_video.mp4", 100):

            for i in range(video_steps):
                print(sumo_sim._current_time_step)
                sumo_sim.next_step()
                #control_traffic_light('0')
                current_step = sumo_sim.current_time_step() ###Andong: changed from sumo_sim.get_step()
                #ego_trajectories = simple_ego_trajectory(sumo_sim, current_step)
                #sumo_sim.forward_ego(ego_trajectories)
                plt.cla()
                ###Andong: video only grab the last frame if using: draw_params = {'trajectory_steps': 1, 'time_begin': i, 'scenario': {'dynamic_obstacle': {'occupancy': {'draw_occupancies': 1}}}}
                draw_object(sumo_sim.commonroad_scenario_at_time_step(sumo_sim._current_time_step),
                            draw_params= draw_params_scenario) #draw_params) ###Andong: there is no "get_scenario() function in sumosimulation class"
                plt.gca().set_aspect('equal')
                plt.xlim(400,1100) # 400,1100
                plt.ylim(440, 540)   # 440. 540
                writer.grab_frame()
    elif choice == 'x':
        sumo_sim.stop()
        break
    else:
        print('Invalid entry. Please choose again.')
