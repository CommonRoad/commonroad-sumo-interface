import os
import subprocess
from itertools import compress
from typing import List
from xml.dom import minidom
from xml.etree import ElementTree as et

import sumolib
import numpy as np
import warnings

from commonroad.common.util import Interval
from lxml import etree
from opendrive2lanelet.io.extended_file_writer import ExtendedCommonRoadFileWriter
from opendrive2lanelet.network import Network
from opendrive2lanelet.opendriveparser.parser import parse_opendrive
from sumo_config.default import EGO_ID_START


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

######################
#Route file related


def find_ego_ids_by_departure_time(rou_file, n_ego_vehicles, departure_time_ego, ego_ids):
    vehicles = sumolib.output.parse_fast(rou_file, 'vehicle', ['id', 'depart'])
    dep_times = []
    veh_ids = []
    for veh in vehicles:
        veh_ids.append(veh[0])
        dep_times.append(int(float(veh[1])))

    if n_ego_vehicles > len(veh_ids):
        warnings.warn('only {} vehicles in route file instead of {}'.format(len(veh_ids), n_ego_vehicles),stacklevel=1)
        n_ego_vehicles = len(veh_ids)

    # check if specified ids exist
    for id in ego_ids:
        if id not in veh_ids:
            warnings.warn('<generate_rou_file> id {} not in route file!'.format_map(id))
            del id

    # assign vehicles as ego by finding closest departure time
    dep_times = np.array(dep_times)
    veh_ids = np.array(veh_ids)
    greater_start_time = np.where(dep_times >= departure_time_ego)[0]
    for index in greater_start_time:
        if len(ego_ids) == n_ego_vehicles:
            break
        else:
            ego_ids.append(veh_ids[index])

    if len(ego_ids) < n_ego_vehicles:
        n_ids_missing = n_ego_vehicles - len(ego_ids)
        ego_ids.extend((veh_ids[greater_start_time[0] - n_ids_missing:greater_start_time[0]]).tolist())

    return ego_ids


def get_scenario_name_from_netfile(filepath:str) -> str:
    scenario_name:str = (os.path.splitext(os.path.basename(filepath))[0]).split('.')[0]
    return scenario_name


def convert_net_to_cr(net_file:str, out_folder:str=None) -> str:
    """
    Converts .net file to CommonRoad xml using netconvert and OpenDRIVE 2 Lanelet Converter.
    :param net_file:
    :param out_folder:
    :return:
    """
    assert isinstance(net_file,str)

    if out_folder is None:
        out_folder = os.path.dirname(net_file)

    # filenames
    scenario_name = get_scenario_name_from_netfile(net_file)
    opendrive_file = os.path.join(out_folder, scenario_name + '.xodr')
    cr_map_file = os.path.join(out_folder, scenario_name + '.cr.xml')

    # convert to OpenDRIVE file using netconvert
    out = subprocess.check_output(['netconvert', '-s', net_file, '--opendrive-output', opendrive_file])

    # convert to commonroad using opendrive2lanelet
    # import, parse and convert OpenDRIVE file
    with open(opendrive_file, "r") as fi:
        open_drive = parse_opendrive(etree.parse(fi).getroot())

    road_network = Network()
    road_network.load_opendrive(open_drive)
    scenario = road_network.export_commonroad_scenario()

    # write CommonRoad scenario to file
    commonroad_writer = ExtendedCommonRoadFileWriter(scenario, source="Converted from SUMO net using netconvert and OpenDRIVE 2 Lanelet Converter")
    with open(cr_map_file, "w") as fh:
        commonroad_writer.write_scenario_to_file_io(file_io=fh)

    return cr_map_file


def generate_rou_file(net_file:str, dt:float, n_vehicles_max:int, departure_time: Interval, n_ego_vehicles:int, departure_time_ego:int, fringe_factor:float, ego_ids=None, veh_per_second=None, out_folder:str=None) -> str:
    """
    Create route & trips files using randomTrips generator.
    :param net_file:
    :param n_vehicles_max:
    :param departure_time:
    :param out_folder:
    :return:
    """
    if out_folder is None:
        out_folder = os.path.dirname(net_file)

    # vehicles per second
    if veh_per_second is not None:
        period = 1 / (veh_per_second * dt)
    else:
        period = 1

    # filenames
    scenario_name = get_scenario_name_from_netfile(net_file)
    rou_file = os.path.join(out_folder, scenario_name + '.rou.xml')
    trip_file = os.path.join(out_folder, scenario_name + '.trips.xml')

    # create route file
    step_per_departure = ((departure_time.end - departure_time.start) / n_vehicles_max)
    try:
        out=subprocess.check_output(['python', os.path.join(os.environ['SUMO_HOME'],'tools/randomTrips.py'), '-n', net_file,
                                    '-o', trip_file, '-r', rou_file, '-b', str(departure_time.start),
                                    '-e', str(departure_time.end), '-p', str(step_per_departure),'--allow-fringe',
                                     '--vehicle-class',str('passenger'),
                                     '--trip-attributes=departLane=\"free\" departSpeed=\"random\" departPos=\"base\"',
                                     '--period',str(period),  '--fringe-factor', str(fringe_factor)
                                     ])
    except subprocess.CalledProcessError as e:
        raise RuntimeError("Command '{}' return with error (code {}): {}".format(e.cmd, e.returncode, e.output))

    # get ego ids and add EGO_ID_START prefix
    #ego_ids = find_ego_ids_by_departure_time(rou_file, n_ego_vehicles, departure_time_ego, ego_ids)
    #write_ego_ids_to_rou_file(rou_file, ego_ids)

    return rou_file


def write_ego_ids_to_rou_file(rou_file:str, ego_ids:List[int]):
    tree = et.parse(rou_file)
    vehicles = tree.findall('vehicle')
    ego_str = {}
    for ego_id in ego_ids:
        ego_str.update({str(ego_id): EGO_ID_START + str(ego_id)})

    for veh in vehicles:
        if veh.attrib['id'] in ego_str:
            veh.attrib['id'] = ego_str[veh.attrib['id']]

    for elem in tree.iter():
        if (elem.text):
            elem.text = elem.text.strip()
        if (elem.tail):
            elem.tail = elem.tail.strip()
    rough_string = et.tostring(tree.getroot(), encoding='utf-8')
    reparsed = minidom.parseString(rough_string)
    text = reparsed.toprettyxml(indent="\t", newl="\n")
    file = open(rou_file, "w")
    file.write(text)