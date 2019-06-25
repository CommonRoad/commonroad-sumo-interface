from itertools import compress
import os
import xml.etree.ElementTree as et

import numpy as np
import warnings
import params


def unit_normal(point1, point2):
    direction = point2 - point1
    normal = np.array([-direction[1], direction[0]])
    return normal / np.linalg.norm(normal)


def lr_vertices_two_edges(edge_points, width):
    """calculate the left and right vertice corresponding to the middle point of edge_points. These vertices lie on the
    angle bisection of the two vertices.
    edge_points: list of three points defining two edges
    width: width of street; 2 * distance of parallel line through vertices to original edge"""

    assert edge_points.shape == (3, 2)

    middle = edge_points[1, :]
    a = edge_points[0, :] - middle
    b = edge_points[2, :] - middle

    a_norm = a / np.linalg.norm(a)
    b_norm = b / np.linalg.norm(b)

    # calculate angle bisector showing to the left when following the edges
    if not np.allclose(a_norm,
                       -b_norm):  # if a and b are aligning, the addition would be zero instead of giving the bisector
        bisector = a_norm + b_norm
        bisector_norm = bisector / np.linalg.norm(bisector)

        # make sure, bisector_norm is pointing to the left using 2D cross product
        cross_prod = b[0] * bisector_norm[1] - b[1] * bisector_norm[0]
        if cross_prod < 0:
            bisector_norm = - bisector_norm
        alpha = calculate_angle(a_norm, b_norm)
        h = 0.5 * width / np.sin(0.5 * alpha)  # h: distance between middle and vertice

    else:
        bisector_norm = np.array([a_norm[1], -a_norm[0]])
        h = 0.5 * width

    left = middle + h * bisector_norm
    right = middle - h * bisector_norm

    return left, right


def get_external_left_right_bounds(sumo_lane):
    """
        computes left and right bound of a straight lanelet (no curved lanelet)
        ignoring neighbouring lanelets
        returns np.array of left and right bounds
    """
    width = sumo_lane.getWidth()
    shape = np.array(sumo_lane.getShape())
    if shape.shape[0] <= 2:
        un = unit_normal(shape[0, :], shape[1, :])

        left = np.array((shape + 0.5 * width * un))
        right = np.array((shape - 0.5 * width * un))

    else:
        # calculate first left right border
        un = unit_normal(shape[0, :], shape[1, :])
        first_left = np.array((shape[0, :] + 0.5 * width * un))
        first_right = np.array((shape[0, :] - 0.5 * width * un))
        # get middle left right border
        middle_left, middle_right = get_middle_left_right_bounds(shape, width)
        # calculate last left right border
        un = unit_normal(shape[-2, :], shape[-1, :])
        last_left = np.array((shape[-1, :] + 0.5 * width * un))
        last_right = np.array((shape[-1, :] - 0.5 * width * un))

        # merge left and right border
        left = np.vstack((first_left, middle_left, last_left))
        right = np.vstack((first_right, middle_right, last_right))

    return left, right


def get_middle_left_right_bounds(central_points, width):
    """
        computes middle left and right bounds for special lanelets
        returns np.array of middle left and right bounds
    """
    shape = central_points
    num_nodes = shape.shape[0]
    left = []
    right = []

    for i in range(0, num_nodes - 2):
        l, r = lr_vertices_two_edges(shape[i:i + 3, :], width)
        left.append(l.tolist())
        right.append(r.tolist())

    return np.array(left), np.array(right)


def calculate_angle(a, b, measure='rad'):
    """
    Calculates the angle between vectors a and b
    :param a: np.array of shape (N,1) or (N,)
    :param b: np.array of shape (N,1) or (N,)
    :return: angle in degrees in [0°, 180°]
    """
    a_norm = a / np.linalg.norm(a)
    b_norm = b / np.linalg.norm(b)
    dot = np.dot(a_norm, b_norm)
    alpha = np.arccos(dot)
    if measure == 'deg':
        alpha = np.rad2deg(alpha)
    elif measure == 'rad':
        pass
    else:
        raise ValueError('{} is not a valid input value. Please choose rad or deg'.format(measure))
    return alpha


def left_right_lanes(curr_lane, lanes_in_same_edge):
    """
    :param curr_lane: reference sumo lane
    :param lanes_in_same_edge: list of sumo lanes that are in same edge, can include own lane
    :return: list of boolean values for each lane in lanes_in_same_edge
    """
    cl_first_segment = np.array(curr_lane.getShape())[:2]  # get first two points of shape = first segment
    cl = cl_first_segment[1] - cl_first_segment[0]
    lane_shapes = [np.array(l.getShape()) for l in lanes_in_same_edge]
    start_projections = [s[0] - cl_first_segment[0] for s in lane_shapes]

    cross_prod = [cl[0] * p[1] - cl[1] * p[0] for p in start_projections]
    left_lanes_bool = [cp > 0 for cp in cross_prod]
    left_lanes = list(compress(lanes_in_same_edge, left_lanes_bool))

    right_lanes_bool = [cp < 0 for cp in cross_prod]
    right_lanes = list(compress(lanes_in_same_edge, right_lanes_bool))
    return left_lanes, right_lanes


def adjacents_on_same_edge(lane):
    """ checks for adjacent lanes on the same edge """
    edge = lane.getEdge()
    lefts, rights = left_right_lanes(lane, edge.getLanes())

    l_start = np.array(lane.getShape()[0])
    left_dists = [np.linalg.norm(np.array(le.getShape()[0]) - l_start) for le in lefts]
    right_dists = [np.linalg.norm(np.array(ri.getShape()[0]) - l_start) for ri in rights]

    # Consider start points of lanes, take that one as adjacent with lowest distance
    left = lefts[left_dists.index(min(left_dists))] if left_dists else None
    right = rights[right_dists.index(min(right_dists))] if right_dists else None
    return left, right


def get_net_file(config_file):
    """
    :param config_file: SUMO configuration file (.sumocfg)
    :return: net-file specified in the configuration file
    """
    if not os.path.isfile(config_file):
        raise FileNotFoundError(config_file)
    tree = et.parse(config_file)
    file_directory = os.path.dirname(config_file)
    # find net-file
    all_net_files = tree.findall('*/net-file')
    if len(all_net_files) != 1:
        raise NetError(len(all_net_files))
    return os.path.join(file_directory, all_net_files[0].attrib['value'])


def get_route_files(config_file):
    """
    :param config_file: SUMO configuration file (.sumocfg)
    :return: net-file and route-files specified in the configuration file
    """
    if not os.path.isfile(config_file):
        raise FileNotFoundError(config_file)
    tree = et.parse(config_file)
    file_directory = os.path.dirname(config_file)

    # find route-files
    all_route_files = tree.findall('*/route-files')
    route_files = []
    if len(all_route_files) < 1:
        raise RouteError()
    for item in all_route_files:
        attributes = item.attrib['value'].split(',')
        for route in attributes:
            route_files.append(os.path.join(file_directory, route))
    return route_files


def initialize_id_dicts(id_convention):
    """From id_convention, create empty nested dict structure for sumo2cr and cr2sumo dicts.
            id_convention: dict with mapping of object type to start number of id"""
    sumo2cr = {}
    cr2sumo = {}
    for k in id_convention:
        sumo2cr[k] = {}
        cr2sumo[k] = {}
    sumo2cr['all_ids'] = {}
    cr2sumo['all_ids'] = {}
    return sumo2cr, cr2sumo

def generate_cr_id(type, sumo_id, ids_sumo2cr):
    """ Generates a new commonroad ID without adding it to any ID dictionary."""
    if type not in params.id_convention:
        raise ValueError(
            '{0} is not a valid type of id_convention. Only allowed: {1}'.format(type, params.id_convention.keys()))
    if sumo_id in ids_sumo2cr[type]:
        warnings.warn('For this sumo_id there is already a commonroad id. No cr ID is generated')
        return ids_sumo2cr[type][sumo_id]
    elif sumo_id in ids_sumo2cr['all_ids']:
        raise ValueError(
            'Two sumo objects of different types seem to have same sumo ID {0}. ID must be unique'.format(sumo_id))
        # If this case happens for auto-generated nets, this code will have to be changed. Conversion of SUMO id to
        # cr id would have to incorporate type.

    cr_id = int(str(params.id_convention[type]) + str(len(ids_sumo2cr[type])))
    return cr_id


def cr2sumo(cr_id, ids_cr2sumo):
    """ gets CommonRoad ID and returns corresponding SUMO ID
    :param ids_cr2sumo:
    """

    if type(cr_id) == list:
        print("id: " + str(cr_id) + ": " + str(ids_cr2sumo['all_ids']))
        print("\n")

    if cr_id is None:
        return None
    elif cr_id in ids_cr2sumo['all_ids']:
        return ids_cr2sumo['all_ids'][cr_id]
    else:
        raise ValueError('Commonroad id {0} does not exist.'.format(cr_id))


def sumo2cr(sumo_id, ids_sumo2cr):
    """ gets SUMO ID and returns corresponding CommonRoad ID """
    if sumo_id is None:
        return None
    elif sumo_id in ids_sumo2cr['all_ids']:
        return ids_sumo2cr['all_ids'][sumo_id]
    else:
        if sumo_id == "":
            warnings.warn('Tried to convert id <empty string>. \
                Check if your net file is complete (e. g. having internal-links,...)')
        raise ValueError('Sumo id \'%s\' does not exist.' % sumo_id)


class NetError(Exception):
    """ Exception raised if there is no net-file or multiple net-files """
    def __init__(self, len):
        self.len = len

    def __str__(self):
        if self.len == 0:
            return repr('There is no net-file.')
        else:
            return repr('There are more than one net-files.')


class RouteError(Exception):
    """ Exception raised if there is no route-file """
    def __str__(self):
        return repr('There is no route-file.')


class EgoForwardingArgumentError(Exception):
    """ Exception raised if ego information has wrong number of arguments"""
    def __init__(self, num_args):
        self.num_args = num_args

    def __str__(self):
        return repr('Ego information has wrong number of arguments. Should have 5 or 6, but got %s.'% self.num_args)


class OutOfLanelet(Exception):
    """ Exception raised if the position of the ego vehicle is outside all lanelets """
    def __init__(self, position):
        self.position = position

    def __str__(self):
        return repr('The position %s is not part of any lanelet.' % self.position)
