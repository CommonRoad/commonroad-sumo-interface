import os

import matplotlib.pyplot as plt
import matplotlib.animation as manimation

from commonroad.visualization.draw_dispatch_cr import draw_object
from sumo_simulation import SumoSimulation
import ego_trajectories
from pathConfig import *
from params import draw_params_scenario

scenarios = {'traci_tls':0, 'three_lane_crossing':1}

############################# Your parameters here ###########################
scenario = scenarios['three_lane_crossing']
#############################################################################

if scenario == scenarios['traci_tls']:
    sumo_config_file = os.path.join(PROJECT_DIR, 'sumo-interface/scenarios/traci_tls/cross.sumocfg')
    xlim = (-5, 700)
    ylim = (-5, 540)
    chosen_sumo_delay = 100  # in ms
    dt = 0.5  # in s
    step_start = 0
    step_stop = 50
    simple_ego_trajectory = ego_trajectories.traci_tls_ego_west_south  # function that calculates ego_trajectory
elif scenario == scenarios['three_lane_crossing']:
    sumo_config_file = os.path.join(PROJECT_DIR, 'sumo-interface/scenarios/cooperative/cross3ltl.sumocfg')
    xlim = (400, 1100)
    ylim = (440, 540)
    chosen_sumo_delay = 100  # in ms take probably 100 ms in combi with 0.4, 250 steps good; departs: 0,5,10
    dt = 0.4  # in s
    step_start = 0
    step_stop = 250
    #choose ego trajectory such that 3 ego vehicles move slowly
    simple_ego_trajectory = ego_trajectories.multiple_egos_cross2tls  # function that calculates ego_trajectory

else:
    raise ValueError('Invalid scenario')




fps = 1000 / chosen_sumo_delay   # use this framerate for the videos to be synchronous
scenario_name = ''
for k,v in scenarios.items():
    if v == scenario:
        video_file_name = 'Demo_' + k +'_'+ str(chosen_sumo_delay) + '_' + str(dt)
        title = 'Demo of '+ k


sumo_sim = SumoSimulation(sumo_config_file, dt)
sumo_sim.initialize(with_gui=False)

plt.rcParams['animation.ffmpeg_path'] = FFMPEG_PATH
FFMpegWriter = manimation.writers['ffmpeg']
metadata = dict(title=title, artist='Buchner, Mitra, Rehm', comment='')
writer = FFMpegWriter(fps=fps, metadata=metadata)

#writer = manimation.FFMpegWriter(fps=fps, codec = 'ffmpeg', metadata = metadata)
fig = plt.figure()

###Andong: call this method to initialize self.scenario
k = sumo_sim.commonroad_scenario_at_time_step(sumo_sim._current_time_step)


egos = sumo_sim.get_all_ego_vehicles()
filename = "videos/"+video_file_name+".mp4"
with writer.saving(fig, filename, 100):
    for i in range(step_stop):
        print(i)
        sumo_sim.next_step()
        current_step = sumo_sim.current_time_step()
        #if not simple_ego_trajectory is None:
        #    ego_information = simple_ego_trajectory(sumo_sim, current_step)
        #    sumo_sim.forward_ego(ego_information)
        if step_start <= i < step_stop:
            plt.cla()
            draw_object(sumo_sim.commonroad_scenario_at_time_step(sumo_sim._current_time_step), draw_params=draw_params_scenario)
            plt.gca().set_aspect('equal')
            plt.xlim(xlim) # (400, 1100)
            plt.ylim(ylim) # (440, 540)
            writer.grab_frame()
sumo_sim.stop()