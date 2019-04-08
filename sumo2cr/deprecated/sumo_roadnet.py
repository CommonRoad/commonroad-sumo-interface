from collections import defaultdict
import logging

import config.default
import matplotlib.pyplot as plt

from commonroad.scenario.lanelet import *
from commonroad.visualization.draw_dispatch_cr import draw_object
from sumo2cr.maps.util import get_external_left_right_bounds, get_middle_left_right_bounds, calculate_angle, \
    adjacents_on_same_edge
from sumo2cr.interface.util import *
import sumolib_net
from config import plot_params


class RoadConverter:
    """Class that offers functionality to convert SUMO road networks into commonroad format. """

    def __init__(self, sumo_net_file):
        self.lanelet_network = None
        self.ids_sumo2cr, self.ids_cr2sumo = initialize_id_dicts(config.default.ID_DICT)

        if not os.path.isfile(sumo_net_file):
            raise FileNotFoundError(sumo_net_file)
        self.sumo_net = sumolib_net.readNet(sumo_net_file, withInternal=True)
        self.net_converted = False
        self.lanelet_network = self._convert_net()
        self.net_converted = True

    def get_lanelet_net(self):
        return self.lanelet_network

    def get_id_dictionaries(self):
        return self.ids_sumo2cr, self.ids_cr2sumo

    def print_lanelet_net(self, with_lane_id=True, with_succ_pred=False, with_adj=False, with_speed=False):
        plt.figure(figsize=(25, 25))
        plt.gca().set_aspect('equal')
        draw_object(self.lanelet_network)
        # plt.savefig('lanelet_network.png', dpi=50)

        ###Andong:
        k = len(self.lanelet_network.lanelets)
        ###change_end
        # add annotations
        for l in self.lanelet_network.lanelets:
            # assure that text for two different lanelets starting on same position is placed differently
            print(l.lanelet_id)
            ###Andong:
            k = k - 1
            noise = 7*k #random.random()
            ###change_end
            info = ''
            if with_lane_id:
                id = 'id: ' + str(l.lanelet_id)
                plt.text(l.center_vertices[0,0] + noise, l.center_vertices[0,1] + noise, id, zorder=100, size=8,
                         color='r',
                         verticalalignment='top')
            if with_succ_pred:
                info = info + '\nsucc: ' + str(l.successor) + ' pred: ' + str(l.predecessor)
            if with_adj:
                info = info + ' \nadj_l: ' + str(l.adj_left) + '; adj_l_same_dir: ' + str(l.adj_left_same_direction)
                info = info + ' \nadj_r: ' + str(l.adj_right) + '; adj_r_same_dir: ' + str(l.adj_right_same_direction)
            if with_speed:
                info = info + '\nspeed limit: ' + str(l.speed_limit)
            plt.plot(l.center_vertices[0, 0], l.center_vertices[0, 1], 'x')
            plt.text(l.center_vertices[0, 0] + noise, l.center_vertices[0, 1] + noise, info, zorder=100, size=8,
                     verticalalignment='top')
        plt.show()

    def _convert_net(self):
        """ Generate commonroad lanelet_net from SUMO net"""
        if self.net_converted:
            return self.lanelet_network
        else:

            # read out sumo xml net file
            net = self.sumo_net
            sumo_edges = net.getEdges()

            # create commonroad lanelet network
            lanelets = []
            lanelets_dict = dict()

            predecessors = defaultdict(list)
            successors = defaultdict(list)
            skip_lane = set()

            self._generate_cr_lane_ids(net)

            for edge in sumo_edges:
                # create all external lanelets
                if not edge.isSpecial():
                    edge_function = edge.getFunction()
                    # straigt external lanes (not in junction)
                    for l in edge.getLanes():
                        if not np.allclose(l.getShape()[0], l.getShape()[1]):

                            # find out adjacent lanes on same edge
                            l_adj_id = r_adj_id = l_adj_same_dir = r_adj_same_dir = None
                            l_adj_int, r_adj_int = adjacents_on_same_edge(l)

                            logging.debug('\ncurrent lane id' + str(l.getID()))
                            if l_adj_int:
                                l_adj_id = l_adj_int.getID()
                                l_adj_same_dir = True
                                logging.debug(str('left adj: ' + str(l_adj_int.getID())))
                            if r_adj_int:
                                r_adj_id = r_adj_int.getID()
                                r_adj_same_dir = True
                                logging.debug(str(' right adj: ' + str(r_adj_int.getID())))

                            opposite_lane = l.getAdjacentOpposite()
                            # check for side of opposite lane (to handle left-hand traffic)
                            if opposite_lane:
                                opp_lane = net.getLane(opposite_lane)
                                seg1 = np.array(l.getShape()[1]) - np.array(l.getShape()[0])
                                vec = np.array(opp_lane.getShape()[-1]) - np.array(l.getShape()[0])
                                cross_prod = seg1[0] * vec[1] - seg1[1] * vec[0]
                                if cross_prod > 0:  # right-hand traffic
                                    assert l_adj_id is None  # left_adj would be overwritten
                                    l_adj_id = opposite_lane
                                    l_adj_same_dir = False
                                elif cross_prod < 0:
                                    assert r_adj_id is None
                                    r_adj_id = opposite_lane
                                    r_adj_same_dir = False
                                else:
                                    raise ('Neigbouring lane has same end point as start point of current lane. \
                                        Check implementation.')

                            left, right = get_external_left_right_bounds(l)
                            center = np.array(l.getShape())
                            id = l.getID()
                            speed = l.getSpeed()
                            lanelet = Lanelet(left, center, right, sumo2cr(id, self.ids_sumo2cr),
                                              adjacent_left=sumo2cr(l_adj_id, self.ids_sumo2cr),
                                              adjacent_left_same_direction=l_adj_same_dir,
                                              adjacent_right=sumo2cr(r_adj_id, self.ids_sumo2cr),
                                              adjacent_right_same_direction=r_adj_same_dir,
                                              speed_limit=speed)
                            lanelets.append(lanelet)
                            lanelets_dict[id] = {'left': left,
                                                 'right': right,
                                                 'center': center,
                                                 'function': edge_function,
                                                 'allowed': l.getAllowed()}

                            outgoings = l.getOutgoing()
                            for out in outgoings:
                                via_lane = out.getViaLaneID()
                                successors[id].append(via_lane)
                                predecessors[via_lane].append(id)

            internal_center_points = dict()
            for edge in sumo_edges:
                edge_function = edge.getFunction()
                # create all internal lanelets
                if edge_function == 'internal':
                    for l in edge.getLanes():
                        lane_shape = l.getShape()
                        if not np.allclose(lane_shape[0], lane_shape[1]):
                            # find out adjacent lanes on same edge # TODO: same for oncoming edges
                            l_adj_id = r_adj_id = l_adj_same_dir = r_adj_same_dir = None
                            l_adj_int, r_adj_int = adjacents_on_same_edge(l)
                            logging.debug('\ncurrent lane id' + str(l.getID()))
                            if l_adj_int:
                                l_adj_id = l_adj_int.getID()
                                l_adj_same_dir = True
                                logging.debug(str('left adj: ' + str(l_adj_int.getID())))
                            if r_adj_int:
                                r_adj_id = r_adj_int.getID()
                                r_adj_same_dir = True
                                logging.debug(str(' right adj: ' + str(r_adj_int.getID())))

                            opposite_lane = l.getAdjacentOpposite()
                            # check for side of opposite lane (to handle left-hand traffic)
                            if opposite_lane:
                                opp_lane = net.getLane(opposite_lane)
                                seg1 = np.array(l.getShape()[1]) - np.array(l.getShape()[0])
                                vec = np.array(opp_lane.getShape()[-1]) - np.array(l.getShape()[0])
                                cross_prod = seg1[0] * vec[1] - seg1[1] * vec[0]
                                if cross_prod > 0:  # right-hand traffic
                                    assert l_adj_id is None  # left_adj would be overwritten
                                    l_adj_id = opposite_lane
                                    l_adj_same_dir = False
                                elif cross_prod < 0:
                                    assert r_adj_id is None
                                    r_adj_id = opposite_lane
                                    r_adj_same_dir = False
                                else:
                                    raise (
                                        'Neigbouring lane has same end point as start point of current lane. \
                                        Check implementation.')

                            id = l.getID()
                            if id in internal_center_points.keys():
                                # check if concatenation point is on straight line:
                                last_seg_1 = internal_center_points[id][-2] - np.array(lane_shape)[0]
                                first_seg_2 = np.array(lane_shape)[1] - np.array(lane_shape)[0]
                                angle = calculate_angle(last_seg_1, first_seg_2, 'deg')
                                # put together central points to create one curved lane
                                if angle > plot_params.straight_angle_dwell:
                                    center = np.concatenate((internal_center_points[id][:-1], np.array(lane_shape)[1:]))
                                else:
                                    center = np.concatenate((internal_center_points[id], np.array(lane_shape)[1:]))

                            else:
                                center = np.array(lane_shape)

                            # find following internal lanes if they exist
                            connections = l.getOutgoing()
                            via_lane_connection = False
                            for conn in connections:
                                via_lane = conn.getViaLaneID()
                                if via_lane:
                                    via_lane_connection = True
                                    skip_lane.add(id)
                                    predecessors[via_lane] = predecessors[id]
                                    successors[predecessors[via_lane][0]].append(via_lane)
                                    if via_lane not in internal_center_points.keys():
                                        internal_center_points[via_lane] = center
                                    else:
                                        internal_center_points[via_lane].append(center)

                            if via_lane_connection:
                                # skip lane if it has following internal lanes
                                continue

                            middle_left, middle_right = get_middle_left_right_bounds(center, l.getWidth())

                            outgoing_lane_id = l.getOutgoing()[0].getToLane().getID()

                            # last left and right bound

                            outgoing_lane = lanelets_dict[outgoing_lane_id]
                            last_left = outgoing_lane['left'][0]
                            last_right = outgoing_lane['right'][0]
                            successors[id].append(outgoing_lane_id)
                            predecessors[outgoing_lane_id].append(id)

                            # first left and right bound
                            incoming_lane = lanelets_dict[predecessors[id][0]]
                            first_left = incoming_lane['left'][-1]
                            first_right = incoming_lane['right'][-1]

                            # bring together first, middle and last bounds
                            if center.shape[0] == 2:
                                left = np.vstack((first_left, last_left))
                                right = np.vstack((first_right, last_right))
                            else:
                                left = np.vstack((first_left, middle_left, last_left))
                                right = np.vstack((first_right, middle_right, last_right))

                            speed = l.getSpeed()
                            lanelet = Lanelet(left, center, right, sumo2cr(id, self.ids_sumo2cr),
                                              adjacent_left=sumo2cr(l_adj_id, self.ids_sumo2cr),
                                              adjacent_left_same_direction=l_adj_same_dir,
                                              adjacent_right=sumo2cr(r_adj_id, self.ids_sumo2cr),
                                              adjacent_right_same_direction=r_adj_same_dir,
                                              speed_limit=speed)
                            lanelets_dict[id] = {'left': left,
                                                 'right': right,
                                                 'center': center,
                                                 'function': edge_function,
                                                 'allowed': l.getAllowed()}
                            lanelets.append(lanelet)

                if edge_function == 'crossing':
                    for lane in edge.getLanes():
                        center = np.array(lane.getShape())
                        left, right = get_external_left_right_bounds(lane)
                        id = lane.getID()

                        # TODO: Shall we add pedestrian crossings as lanelets?
                        # lanelet = Lanelet(left, center, right, id)
                        # lanelets.append(lanelet)
                        lanelets_dict[id] = {'left': left,
                                             'right': right,
                                             'center': center,
                                             'function': edge_function,
                                             'allowed': lane.getAllowed()}

            for lanelet in lanelets:
                id = lanelet.lanelet_id
                for predecessor in predecessors[cr2sumo(id, self.ids_cr2sumo)]:
                    if predecessor not in skip_lane:
                        lanelet.predecessor.append(sumo2cr(predecessor, self.ids_sumo2cr))
                for successor in successors[cr2sumo(id, self.ids_cr2sumo)]:
                    if successor not in skip_lane:
                        lanelet.successor.append(sumo2cr(successor, self.ids_sumo2cr))

            lanelet_network = LaneletNetwork.create_from_lanelet_list(lanelets)
            return lanelet_network

    def _generate_cr_lane_ids(self, net):
        """ generates CommonRoad IDs for all lanes in the SUMO Network"""
        for e in net.getEdges():
            for l in e.getLanes():
                if e.isSpecial():
                    self._create_cr_id('laneSpecial', l.getID())
                else:
                    self._create_cr_id('laneExt', l.getID())

    def _create_cr_id(self, type, sumo_id):
        """
        Generates a new cr ID and adds it to ID dictionaries
        :param type: one of the keys in params.id_convention; the type defines the first digit of the cr_id
        :param sumo_id:
        :return: cr_id as int
        """
        cr_id = generate_cr_id(type, sumo_id, self.ids_sumo2cr)
        self.ids_sumo2cr[type][sumo_id] = cr_id
        self.ids_sumo2cr['all_ids'][sumo_id] = cr_id
        self.ids_cr2sumo[type][cr_id] = sumo_id
        self.ids_cr2sumo['all_ids'][cr_id] = sumo_id

        return cr_id

