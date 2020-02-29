# sumo id prefix
from commonroad.common.util import Interval

EGO_ID_START = 'egoVehicle'
# CommonRoad id prefixes
ID_DICT={'laneExt': 1, 'laneSpecial': 2, 'obstacleVehicle': 3, 'egoVehicle': 4}


class SumoCommonRoadConfig():
    verbose = False
    # simulation
    dt = 0.1  # length of simulation step of the interface
    delta_steps = 2  # number of sub-steps simulated in SUMO during every dt
    presimulation_steps = 30  # number of time steps before simulation with ego vehicle starts
    simulation_steps = 100  # number of simulated (and synchronized) time steps
    with_sumo_gui = False

    # plotting
    video_start = 1
    video_end = 100  # TODO: calculate based on the road length and speed --> let the ego goal to be far enough from initial state
    scenario_name = '<scenario_name>'
    # autoscale plot limits; plot_x1,plot_x2, plot_y1, plot_y2 only works if plot_auto is False
    plot_auto = True
    center_ego_vehicle = True  # video is centered at ego vehicle
    # axis limits of plot
    plot_x1 = 450
    plot_x2 = 550
    plot_y1 = 65
    plot_y2 = 1100
    figsize_x = 15
    figsize_y= 15
    window_width = 150
    window_height = 200

    # ego vehicle
    ego_veh_width = 2.0
    ego_veh_length = 5.0

    # other vehicles max. size
    vehicle_length_max = 5.3
    vehicle_width_max = 2.0
    vehicle_length_min = 4.5
    vehicle_width_min = 1.6

    #ego vehicle sync parameters
    lanelet_check_time_window = int(2/dt)  # Time window to detect the lanelet change in seconds
    protection_margin = 2.0  # The absolute margin allowed between the planner position and ego position in SUMO
    consistency_window = 4  # Variable can be used  to force the consistency to certain number of steps
    lane_change_sync = False  # Used to limit the sync mechanism only to movexy
    lane_change_tol = 0.00  # tolerance for detecting start of lane change

    # vehicle behavior
    """
    'minGap': minimum gap between vehicles
    'accel': maximum acceleration allowed
    'decel': maximum deceleration allowed (absolute value)
    'maxSpeed': maximum speed. sumo_default 55.55 m/s (200 km/h)
    'lcStrategic': eagerness for performing strategic lane changing. Higher values result in earlier lane-changing. sumo_default: 1.0
    'lcSpeedGain': eagerness for performing lane changing to gain speed. Higher values result in more lane-changing. sumo_default: 1.0
    'lcCooperative': willingness for performing cooperative lane changing. Lower values result in reduced cooperation. sumo_default: 1.0
    'sigma': [0-1] driver imperfection (0 denotes perfect driving. sumo_default: 0.5
    'speedDev': [0-1] deviation of the speedFactor. sumo_default 0.1
    'speedFactor': [0-1] The vehicles expected multiplicator for lane speed limits. sumo_default 1.0
    """
    add_driving_params = True
    driving_params = {'minGap': Interval(2, 2),
                      'accel': Interval(2, 2.5),
                      'decel': Interval(4, 5.5),
                      'maxSpeed': Interval(55.55, 55.55),
                      'lcStrategic': Interval(20, 200),
                      'lcSpeedGain': Interval(5, 30),
                      'lcCooperative': Interval(1, 1),
                      'sigma': Interval(0.5, 0.7),
                      'speedDev': Interval(0.4, 0.8),
                      'speedFactor': Interval(0.8, 1.0)}