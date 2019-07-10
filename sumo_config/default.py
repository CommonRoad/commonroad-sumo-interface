# sumo id prefix
EGO_ID_START = 'egoVehicle'
# CommonRoad id prefixes
ID_DICT={'laneExt': 1, 'laneSpecial': 2, 'obstacleVehicle': 3, 'egoVehicle': 4}


class SumoCommonRoadConfig():
    verbose = True
    # simulation
    dt = 0.1  # length of simulation step of the interface
    delta_steps = 2  # number of sub-steps simulated in SUMO during every dt
    presimulation_steps = 10  # time step at which synchronization of ego vehicle starts

    # plotting
    video_start = 1
    video_end = 100  # TODO: calculate based on the road length and speed --> let the ego goal to be far enough from initial state
    scenario_name = '<scenario_name>'
    plot_auto = True  #plot_x1,plot_x2, plot_y1, plot_y2 only works if plot_auto is False
    plot_x1 = 450     #plot_x1 and plot_x2 defines the range of plotted scnario in x axis
    plot_x2 = 550
    plot_y1 = 650	   #plot_y1 and plot_y2 defines the range of plotted scnario in y axis
    plot_y2 = 1100
    figsize_x = 15
    figsize_y= 15
    window_width = 150
    window_height = 200

    # ego vehicle
    ego_veh_width = 2.0
    ego_veh_length = 5.0

    # optional parameters when using interactive interface
    simulation_steps = 100  # number
    with_sumo_gui = False
    command_line_input = False  # if true, ignore the simulation_step and ask in command line

    #ego vehicle sync parameters
    lanelet_check_time_window = int(2/dt) #Time window to detect the lanelet change in seconds
    debug_mode = True #Flag enables debug messages in the console
    protection_margin = 2.0 #The absolute margin allowed between the planner position and ego position in SUMO
    consistency_window = 4 #Variable can be used  to force the consistency to certain number of steps
    lane_change_sync = True #Used to limit the sync mechanism only to movexy
    lane_change_tol = 0.00 # tolerance for detecting start of lane change