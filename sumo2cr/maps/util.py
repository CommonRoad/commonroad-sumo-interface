from itertools import compress

import numpy as np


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