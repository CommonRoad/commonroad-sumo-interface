import os

import matplotlib.pyplot as plt
import matplotlib.animation as manimation

from commonroad.visualization.draw_dispatch_cr import draw_object
from sumo_simulation import SumoSimulation
import ego_trajectories
from pathConfig import *

scenarios = {'traci_tls':0}

############################# Your parameters here ###########################
scenario = scenarios['traci_tls']
#############################################################################

if scenario == scenarios['traci_tls']:
    sumo_config_file = os.path.join(PROJECT_DIR, 'SUMO-CR-Interface/scenarios/traci_tls/cross.sumocfg')
    xlim = (-5, 50)
    ylim = (350, 550)
    chosen_sumo_delay = 100  # in ms
    dt = 0.5  # in s
    step_start = 0
    step_stop = 20
    simple_ego_trajectory = ego_trajectories.traci_tls_ego_west_south  # function that calculates ego_trajectory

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

#plt.rcParams['animation.ffmpeg_path'] = FFMPEG_PATH
FFMpegWriter = manimation.writers['ffmpeg']
metadata = dict(title=title, artist='Buchner, Mitra, Rehm', comment='')
writer = FFMpegWriter(fps=fps, metadata=metadata)

fig = plt.figure()


egos = sumo_sim.get_all_ego_vehicles()
filename = "videos/"+video_file_name+".mp4"
with writer.saving(fig, filename, 100):
    for i in range(step_stop):
        print(i)
        sumo_sim.next_step()
        current_step = sumo_sim.get_step()
        if simple_ego_trajectory:
            ego_information = simple_ego_trajectory(sumo_sim, current_step)
            sumo_sim.forward_ego(ego_information)
        if step_start <= i < step_stop:
            plt.cla()
            draw_object(sumo_sim.get_scenario())
            plt.gca().set_aspect('equal')
            plt.xlim(xlim)
            plt.ylim(ylim)
            writer.grab_frame()
sumo_sim.stop()
