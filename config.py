class SumoCRconfig():
    def __init__(self):
        #simulation
        self.dt = 0.2 # length of simulation step
        self.delta_steps = 2 # number of substeps simulated in SUMO during every self.dt
        self.simulation_step_in_command_line = False #if true, ignore the simulation_step
        self.simulation_steps = 100

        # plotting
        self.video_start = 50
        self.video_end = 90
        self.scenario_name =  'traci_tls'
        self.with_gui = False
        self.plot_auto = False  #plot_x1,plot_x2, plot_y1, plot_y2 only works if plot_auto is False
        self.plot_x1 = 450     #plot_x1 and plot_x2 defines the range of plotted scnario in x axis
        self.plot_x2 = 550
        self.plot_y1 = 650	   #plot_y1 and plot_y2 defines the range of plotted scnario in y axis
        self.plot_y2 = 1100
        self.time_step = 100

        # ego vehicle
        self.ego_veh_width = 2.0
        self.ego_veh_length = 5.0

conf = SumoCRconfig()