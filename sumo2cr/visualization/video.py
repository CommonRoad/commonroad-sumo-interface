from commonroad.visualization.draw_dispatch_cr import draw_object
from matplotlib import pyplot as plt, animation as manimation
from config.plot_params import draw_params_obstacle, draw_params_ego
from pathConfig import FFMPEG_PATH
import warnings
import os
import time
from sumo2cr.interface.sumo_simulation import SumoSimulation

def create_video(sumo_sim: SumoSimulation, video_start:int, video_end:int, out_folder:str=None, traj_samples=None):
    """
    record the simulated process according to the begin and end step

    :param sumo_sim: the sumo simulation instance
    :param video_start: starting step of the recorded video
    :param video_stop: stopping step of the recorded video
    :param out_folder: folder for video output
    :return:
    """
    if video_start < 1 or video_end > sumo_sim.current_time_step:
        warnings.warn('<create_video>: Requesting time interval [{},{}] that has not been simulated yet. Choose from interval [1,{}]'
                      .format(video_start,video_end,sumo_sim.current_time_step),stacklevel=2)
        return

    if out_folder is None:
        out_folder = os.path.join(os.path.dirname(__file__), '../..', 'videos/')

    if not os.path.isdir(out_folder):
        raise ValueError('out_folder {} does not exist.'.format(out_folder))

    timestamp = time.strftime("%Y-%m-%d-%H%M%S")
    video_file_name = out_folder + str(sumo_sim.scenarios.scenario_name) +'_' + timestamp + '.mp4'

    # Prerequisite: 'ffmpeg' must be installed and its path has to be written to FFMPEG_PATH in var_dict.py
    frames_per_second = 1/(sumo_sim.dt)

    plt.rcParams['animation.ffmpeg_path'] = FFMPEG_PATH
    FFMpegWriter = manimation.writers['ffmpeg']
    metadata = dict(title='Simulation Movie')
    writer = FFMpegWriter(fps=frames_per_second, metadata=metadata)

    fig = plt.figure(figsize=(sumo_sim.conf.figsize_x, sumo_sim.conf.figsize_y))
    plt.ioff()
    traj_sample_color = 'gray'
    # if sumo_sim.conf.plot_auto is True:
    #     plot_limits = None
    # else:
    #     plot_limits = [sumo_sim.conf.plot_x1, sumo_sim.conf.plot_x2, sumo_sim.conf.plot_y1, sumo_sim.conf.plot_y2]

    with writer.saving(fig, video_file_name, 100):

        for t in range (video_start, video_end):
            # add time interval to params
            ego_veh = sumo_sim.get_ego_obstacles(t)
            draw_params_ego.update({'time_begin': 0, 'time_end': video_end})
            draw_params_obstacle.update({'time_begin': 0, 'time_end': video_end+20})

            print(t)
            plt.cla()

            # set plot limits
            if (sumo_sim.conf.plot_auto == False):
                if sumo_sim.conf.focus_ego_vehicle is True and len(ego_veh) > 0:
                    pos = ego_veh[0].initial_state.position
                    plot_limits = [-sumo_sim.conf.window_width/2  + pos[0], sumo_sim.conf.window_width/2  + pos[0],
                                   -sumo_sim.conf.window_height/2 + pos[1], sumo_sim.conf.window_height/2 + pos[1]]

                else:
                    plot_limits = [sumo_sim.conf.plot_x1, sumo_sim.conf.plot_x2,
                                   sumo_sim.conf.plot_y1, sumo_sim.conf.plot_y2]
            else:
                plot_limits = None

            draw_object(sumo_sim.commonroad_scenario_at_time_step(t), draw_params=draw_params_obstacle, plot_limits=plot_limits)

            # draw ego vehicles
            draw_object(ego_veh, draw_params=draw_params_ego)

            # draw_sampled trajectories
            if traj_samples is not None:
                for traj in traj_samples[t]:
                    plt.plot(traj.x, traj.y,
                             color=traj_sample_color)

            #add title and timestep to movie
            plt.title("Scenario {}, t = {:.2f} s".format(sumo_sim.scenarios.scenario_name,float(t)*sumo_sim.dt), fontdict=None, loc='center', pad=None) #**kwargs)
            plt.text(x=20, y=5, s="Current Time Step:"+str(t))
            plt.gca().set_aspect('equal')

            if plot_limits is None:
                plt.autoscale()
            else:
                plt.xlim(plot_limits[0],plot_limits[1])
                plt.ylim(plot_limits[2],plot_limits[3])

            #only for paper
            #plt.savefig(PROJECT_DIR+'/sumo-interface/videos/bremsen_lane_change/'+str(current_step)+'.svg')
            plt.draw()
            writer.grab_frame()


def create_plot(sumo_sim, scenario_name):
    """
    create a plot of the current simulation
    :param sumo_sim: instance of simulation
    :param scenario_name: name of the scenario where simulation happen

    :return:
    """
    #plt.figure(figsize=(25, 10))
    plt.title(str(scenario_name), fontdict=None, loc='center', pad=None) #**kwargs)
    plt.text(x=20, y=5, s="Current Time Step:"+str(sumo_sim.current_time_step))
    #draw_params = {'scenario': {'dynamic_obstacle': {'occupancy': {'draw_occupancies': 1}}}}
    draw_params = {'scenario': {'static_obstacle':{'shape':{'circle':{'facecolor': '#3399ff', 'edgecolor': '#0066cc'}}}}}
    draw_object(sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step,show_ego=True),
                draw_params=draw_params)
    if (sumo_sim.plot_auto == False):
        plt.xlim(sumo_sim.plot_x1, sumo_sim.plot_x2) # 400,1100 // (490, 520) sumo paper vertical//(0, 400) paralle bremsen
        plt.ylim(sumo_sim.plot_y1, sumo_sim.plot_y2)   # 440. 540   // (920, 1000) sumo paper vertical // (450, 550) bremsen
    else:
        plt.autoscale()
    plt.gca().set_aspect('equal')
    plt.show()# set fps