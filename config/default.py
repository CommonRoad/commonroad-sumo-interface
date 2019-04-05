

class SumoCommonRoadConfig():
    #simulation
    dt = 0.2 # length of simulation step
    delta_steps = 2 # number of substeps simulated in SUMO during every dt
    command_line_input = False  # if true, ignore the simulation_step and ask in command line
    simulation_steps = 100

    # plotting
    video_start = 1
    video_end = 100
    scenario_name = '<scenario_name>'
    with_gui = False
    plot_auto = True  #plot_x1,plot_x2, plot_y1, plot_y2 only works if plot_auto is False
    plot_x1 = 450     #plot_x1 and plot_x2 defines the range of plotted scnario in x axis
    plot_x2 = 550
    plot_y1 = 650	   #plot_y1 and plot_y2 defines the range of plotted scnario in y axis
    plot_y2 = 1100
    figsize_x = 10
    figsize_y= 20
    time_step = 100

    # ego vehicle
    presimulation_steps = 10 # time step at which synchronization starts
    ego_veh_width = 2.0
    ego_veh_length = 5.0
