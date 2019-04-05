
EGO_ID_START = 'egoVehicle'

ID_DICT={'laneExt': 1, 'laneSpecial': 2, 'obstacleVehicle': 3, 'egoVehicle': 4}

# visualization parameter
basic_shape_parameters_obs = {'opacity': 1.0,
                                   'facecolor': '#1d7eea',
                                   'edgecolor': '#0066cc',
                                   'zorder': 20}

basic_shape_parameters_ego = {'opacity': 1.0,
                                   'facecolor': '#d95558',
                                   'edgecolor': '#831d20',
                                   'linewidth': 0.5,
                                   'zorder': 20}

draw_params_obstacle = {'dynamic_obstacle': {
                            'draw_shape': True,
                            'draw_icon': False,
                            'draw_bounding_box': True,
                            'show_label': True,
                            'trajectory_steps': 25,
                            'zorder': 20,
                            'shape': basic_shape_parameters_obs,
                            'occupancy': {
                                'draw_occupancies': 1,  # -1= never, 0= if prediction of vehicle is set-based, 1=always
                                'shape': {
                                    'opacity': 0.2,
                                       'facecolor': '#1d7eea',
                                       'edgecolor': '#0066cc',
                                       'zorder': 18,
                                }
                            }
                        }}

draw_params_ego = {'dynamic_obstacle': {
                            'draw_shape': True,
                            'draw_icon': False,
                            'draw_bounding_box': True,
                            'show_label': True,
                            'trajectory_steps': 100,
                            'zorder': 20,
                            'shape': basic_shape_parameters_ego,
                            'occupancy': {
                                'draw_occupancies': 1,  # -1= never, 0= if prediction of vehicle is set-based, 1=always
                                'shape': {
                                    'opacity': 0.2,
                                    'facecolor': '#d95558',
                                    'edgecolor': '#831d20',
                                    'zorder': 18,
                                }
                            }
                    }}