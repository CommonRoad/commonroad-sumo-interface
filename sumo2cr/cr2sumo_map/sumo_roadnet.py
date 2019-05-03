from collections import defaultdict
import logging
import random

import matplotlib.pyplot as plt

from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.file_writer import CommonRoadFileWriter, OverwriteExistingFile
from commonroad.scenario.scenario import Scenario
from commonroad.planning.planning_problem import PlanningProblemSet
from commonroad.scenario.lanelet import *
from commonroad.visualization.draw_dispatch_cr import draw_object
from .sumo_simulation_helper import *
import sumolib_net
import sumolib
# TODO: investigate whether this can be useful to us (not according to their help)
from sumolib.files.selection import write
import sumo2cr.cr2sumo_map.params as params
#from sumolib_net.generator.network import Edge, Lane, Node
from sumolib_net.node import Node
from sumolib_net.edge import Edge
from sumolib_net.lane import Lane
import xml.dom
# from sumolib.scenario.scenarios.basic_cross import Scenario_BasicCross
import shapely
import xml.etree.cElementTree as ET
from descartes import PolygonPatch
import xml.dom.minidom as minidom


class RoadConverter:
    """Class that offers functionality to convert SUMO road networks into CommonRoad format and Vice-Versa. """

    def __init__(self, net_file):
        self.lanelet_network = None
        self.ids_sumo2cr, self.ids_cr2sumo = initialize_id_dicts(params.id_convention)

        if not os.path.isfile(net_file):
            raise FileNotFoundError(net_file)
        self.net_converted = False
        self.scenario, _ = CommonRoadFileReader(net_file).open()
        self.lanelet_network = self.scenario.lanelet_network

        # draw incoming network
        self.print_lanelet_net(figure_title='CommonRoad network to be converted')

        self.sumo_net = self._convert_net(display_debug=True)
        self.net_converted = True

    def write_net(self, output_path):
        # TODO: write XML handler for SUMO (they do not offer it, see: https://www.eclipse.org/lists/sumo-user/msg00659.html)
        # write edge file:
        with open(output_path+'_edges.net.xml', 'w+') as output_file:
            sumolib.writeXMLHeader(output_file, '')
            root = ET.Element('root')
            edges = ET.SubElement(root, 'edges')
            #for edge in self.sumo_net.getEdges():
            for _, edge in self.sumo_edges.items():
                print('Adding edge', edge, 'with from', edge.getFromNode())
                edge_et = ET.SubElement(edges, 'edge')
                edge_et.set('from', str(edge.getFromNode().getID()))
                edge_et.set('id', str(edge.getID()))
                edge_et.set('to', str(edge.getToNode().getID()))
                for idx, lane in enumerate(self.lanes_sumo_edges[edge]):
                    # format: <lane id=":0_2_0" index="0" speed="15.28" length="11.19" shape="509.71,503.80 510.67,506.82 511.26,509.19 511.57,511.60 511.66,514.75"/>
                    lane = ET.SubElement(edge_et, 'lane')
                    lane.set('id', str(idx))
                    lane.set('speed', str(lane.getSpeed()))
                    lane.set('length', str(lane.getLength()))
            output_str = ET.tostring(edges, encoding='utf8', method='xml').decode("utf-8")
            print(output_str)
            reparsed = minidom.parseString(output_str)
            output_file.write(reparsed.toprettyxml(indent="\t"))

        with open(output_path+'_nodes.net.xml', 'w+') as output_file:
            sumolib.writeXMLHeader(output_file, '')
            root = ET.Element('root')
            nodes = ET.SubElement(root, 'nodes')
            # for node in self.sumo_net.getNodes():
            for _, node in self.sumo_nodes.items():
                ET.SubElement(nodes, 'node', id=str(node.getID()), x=str(node.getCoord()[0]),
                              y=str(node.getCoord()[1]))

            output_str = ET.tostring(nodes, encoding='utf8', method='xml').decode("utf-8")
            reparsed = minidom.parseString(output_str)
            output_file.write(reparsed.toprettyxml(indent="\t"))

            #tree = ET.ElementTree(root)
            #tree.write(output_path+'_nodes.net.xml')

    def get_lanelet_net(self):
        return self.lanelet_network

    def get_id_dictionaries(self):
        return self.ids_sumo2cr, self.ids_cr2sumo

    def print_lanelet_net(self, with_lane_id=True, with_succ_pred=False, with_adj=False, with_speed=False,
                          figure_title=None):
        plt.figure(figsize=(25, 25))
        if figure_title is not None:
            plt.title(figure_title)
        plt.gca().set_aspect('equal')
        draw_object(self.lanelet_network)
        # plt.savefig('lanelet_network.png', dpi=50)

        # add annotations
        for l in self.lanelet_network.lanelets:
            # assure that text for two different lanelets starting on same position is placed differently
            noise = random.random()
            info = ''
            if with_lane_id:
                # todo: add colored display of the lanes so that each lane can be distinguished better
                id = 'id: ' + str(l.lanelet_id)
                centroid = np.array(l.convert_to_polygon().shapely_object.centroid)
                plt.text(centroid[0], centroid[1], id, zorder=100, size=8,
                         color='r', verticalalignment='top')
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

    def _convert_net(self, display_debug=False):
        """ Generate SUMO net from CommonRoad"""
        print('Starting CR2SUMO conversion')

        sumo_net = sumolib_net.Net()
        self.explored_lanelet_ids = set()

        # we will use running IDs for now
        self.running_node_id = 0
        self.running_edge_id = 0

        # other values required for node/edge creation (using hardcoded values for now as they are not provided in CR)
        edge_priority = 1
        edge_function = 'normal'
        self.node_type = 'priority'

        # maps lanelets to CR objects, which can be either nodes or edges
        self.lanelet_to_SUMO_edge_map = {}
        self.lanelet_to_SUMO_node_map = {}

        # already created sumo nodes and ids, mapping id to node/edge
        self.sumo_nodes = {}
        self.sumo_edges = {}
        # save lanes belonging to either nodes or edges, mapping node/edge id to lane
        self.lanes_sumo_edges = {}
        self.lanes_sumo_nodes = {}

        # make a run to merge lanelets and assign all to the corresponding pre/successors
        for lanelet in self.lanelet_network.lanelets:
            if lanelet.lanelet_id in self.explored_lanelet_ids:
                continue

            print('Explored lanelet IDs ', self.explored_lanelet_ids)

            # first, calculate all the adjacent lanelets in the same driving direction that will comprise an edge
            slice_lanelet_ids = [[lanelet_id] for lanelet_id in self._calc_slice_lanelets(lanelet)]
            for lanelet_id in slice_lanelet_ids:
                self.explored_lanelet_ids.add(lanelet_id[0])

            if display_debug:
                print('From lanelet ' + str(lanelet.lanelet_id) + ' a slice containing following lanelets was '
                                                                  'computed: ' + str(slice_lanelet_ids))

            edge_lanelet_ids = [slice_lanelet_id for slice_lanelet_id in slice_lanelet_ids]

            # get SUMO ids for edge creation
            current_edge_id = self._get_running_edge_id()
            slice_start = copy.deepcopy(slice_lanelet_ids)
            print('Initial slice ids', slice_lanelet_ids)
            from_node, from_node_lanelet_ids = self._follow_slice(slice_lanelet_ids, edge_lanelet_ids, 'backward',
                                                                  display_debug=display_debug)
            print('Edge lanelet ids after going backward: ', edge_lanelet_ids)
            print('Initial slice ids', slice_start)
            to_node, to_node_lanelet_ids = self._follow_slice(slice_start, edge_lanelet_ids,
                                                              direction='forward', display_debug=display_debug)
            print('Edge lanelet ids after going forward: ', edge_lanelet_ids)

            # store lanelet ID mapping to SUMO edge ID
            for edge_lanelet_id in edge_lanelet_ids:
                self.lanelet_to_SUMO_edge_map[edge_lanelet_id[0]] = current_edge_id

            if display_debug:
                self._draw_lanelets(edge_lanelet_ids, 'Lanelets of edge with ID ' + str(current_edge_id))

            # print('Found edge lanelet ids ', edge_lanelet_ids)
            # # reorder to lane form from slice form
            # lane_lanelet_ids = [list() for _ in range(len(edge_lanelet_ids[0]))]
            # for i in range(len(edge_lanelet_ids[0])):
            #     lane_lanelet_ids[i].extend([slice_lanelet_ids[i] for slice_lanelet_ids in edge_lanelet_ids])
            #
            # print('Converted lane lanelet id list: ', lane_lanelet_ids)


            # sumo_net.addEdge(running_edge_id, running_node_id, running_node_id + 1, prio=1, function='normal',
            #                  name=str('Edge '+str(running_edge_id)))
            # running_edge_id += 1

            # formulate successor and predecessor nodes
            if from_node not in self.sumo_nodes:
                # todo: pre-set edge ids for incoming/outgoing lanelets so they match in the final network
                print('Generating non-existant from node')
                self.sumo_nodes[from_node] = self._generate_sumo_node(from_node, from_node_lanelet_ids,
                                                                      display_debug=display_debug)

            if to_node not in self.sumo_nodes:
                print('Generating non-existant to node')
                self.sumo_nodes[to_node] = self._generate_sumo_node(to_node, to_node_lanelet_ids,
                                                                    display_debug=display_debug)

            # add the sumo edge we currently followed
            edge_name = str([self.lanelet_network.find_lanelet_by_id(lanelet_id).lanelet_id
                                            for lane in edge_lanelet_ids for lanelet_id in lane])
            generated_edge = Edge(id=current_edge_id, fromN=self.sumo_nodes[from_node],
                                  toN=self.sumo_nodes[to_node], prio=edge_priority, function=edge_function,
                                  name=edge_name)
            if display_debug:
                print('Created a SUMO edge with id', current_edge_id, 'from node', from_node, 'to node', to_node,
                      'named', edge_name)

            self.sumo_edges[current_edge_id] = generated_edge
            self.lanes_sumo_edges[current_edge_id] = []

            # add lanes contained within the edge
            for lane_ids in edge_lanelet_ids:
                self.lanes_sumo_edges.append(self._convert_cr_ids_to_sumo_lane_in_edge(lane_ids, current_edge_id, display_debug=display_debug))

            print('Explored lanes so far: ', self.explored_lanelet_ids)

            self.sumo_nodes[to_node].addIncoming(generated_edge)
            self.sumo_nodes[from_node].addOutgoing(generated_edge)

            # todo: visualize network (draw which lane/edge each lanelet belongs to)


            #print('All explored overlapping lanelet ids: ', explored_overlapping_lanelet_ids)

            # # add the junction as a node if we have found overlaps
            # # calculate the center of the node
            # node_lanelet_ids = list(explored_overlapping_lanelet_ids)
            # node_x, node_y = self._calc_node_center(node_lanelet_ids)
            #
            # #if display_debug:
            # print('Adding node with the ID ' + str(running_node_id) + ' containing the lanelets ' +
            #       str(node_lanelet_ids))
            #
            # new_node = Node(running_node_id, type=node_type, coord=[node_x, node_y], incLanes=node_lanelet_ids)
            # for lanelet_id in explored_overlapping_lanelet_ids:
            #     lanelet_to_CR_node_map[running_node_id] = lanelet_id
            #
            # sumo_net.addNode(running_node_id, coord=None, incLanes=list(explored_overlapping_lanelet_ids))
            # running_node_id += 1

        #from networkx.drawing.nx_agraph import write_dot
        #write_dot(drivable_network.get_network_graph(), 'Drivable_graph.dot')

        # NOT USED FOR NOW, JUST USE CR IDS
        #self._generate_cr_lane_ids(drivable_network)
        # for corridor in drivable_network.get_corridors():
        #     sumo_net.addNode(corridor)
        #     sumo_net.addConnection()
        #     sumo_net.addLane()

        return sumo_net

    def _follow_slice(self, slice_lanelet_ids, edge_lanelet_ids, direction, display_debug=False):
        skip_first = True
        if direction not in ['forward', 'backward']:
            raise ValueError('Invalid direction provided in follow_slice: '+str(direction))

        overlapping_lanelet_ids = self._check_overlapping_slice_lanelets(slice_lanelet_ids,
                                                                         display_debug=display_debug)

        print("Initial slice lanelet ids ", slice_lanelet_ids, 'overlapping lanelet ids', overlapping_lanelet_ids)

        if len(overlapping_lanelet_ids) != 0:
            print('Initial slice is already overlapping, skipping')
            to_node = self._get_running_node_id()
            slice_lanelet_ids.append(overlapping_lanelet_ids)
            for slice_lanelet_id in [slice_lanelet for slice_chain in slice_lanelet_ids for slice_lanelet in slice_chain]:
                self.lanelet_to_SUMO_node_map[slice_lanelet_id] = to_node

        while len(overlapping_lanelet_ids) == 0:
            for slice_lanelet_id in slice_lanelet_ids:
                self.explored_lanelet_ids.add(slice_lanelet_id[0])
            # in this case we have a junction with things merging in/out and have to create a SUMO node
            if len(slice_lanelet_ids) != len(edge_lanelet_ids):
                to_node = self._get_running_node_id()
                for slice_lanelet_id in slice_lanelet_ids:
                    self.lanelet_to_SUMO_node_map[slice_lanelet_id] = to_node
                break
            # otherwise, we assign map all lanelets in the current slice to the SUMO edge
            if not skip_first:
                for idx, slice_lanelet_id in enumerate(slice_lanelet_ids):
                    if direction == 'forward':
                        edge_lanelet_ids[idx].append(slice_lanelet_id[0])
                    elif direction == 'backward':
                        edge_lanelet_ids[idx].insert(0, slice_lanelet_id[0])
            if skip_first:
                skip_first = False

            # follow slice in the provided direction
            next_slice_ids = []
            junction_found = False
            for slice_id in slice_lanelet_ids:
                if slice_id is None:
                    next_slice_ids.append([None])
                if direction == 'forward':
                    successors = self.lanelet_network.find_lanelet_by_id(slice_id[0]).successor
                elif direction == 'backward':
                    successors = self.lanelet_network.find_lanelet_by_id(slice_id[0]).predecessor
                if successors is not None and successors != []:
                    if direction == 'forward':
                        next_slice_ids.append(successors)
                    elif direction == 'backward':
                        next_slice_ids.insert(0, successors)
                    if len(successors) > 1:
                        junction_found = True
                else:
                    if direction == 'forward':
                        next_slice_ids.append([None])
                    elif direction == 'backward':
                        next_slice_ids.insert(0, [None])

            slice_lanelet_ids = next_slice_ids

            if junction_found:
                if display_debug:
                    print('A junction was encountered while following', direction, 'containing the following lanelets',
                          slice_lanelet_ids)
                # check if the junction contains any other nodes just to be safe
                slice_lanelet_ids = self._check_overlapping_slice_lanelets(slice_lanelet_ids,
                                                                           display_debug=display_debug)
                if display_debug:
                    print('Final node generated from junction after overlap check contains the following lanelets:',
                          slice_lanelet_ids)

                # if we have already explored this node junction, then we have an already assigned node ID
                # otherwise we will assign one
                to_node = self._get_slice_node_id(slice_lanelet_ids)
                if to_node is None:
                    to_node = self._get_running_node_id()
                    for junction_lanelet_id in slice_lanelet_ids:
                        self.lanelet_to_SUMO_node_map[junction_lanelet_id] = to_node
                # convert to correct format for processing
                slice_lanelet_ids = [slice_lanelet_ids]
                if display_debug:
                    print('A junction was found while following', direction, 'to the slice with lanelet ids',
                          slice_lanelet_ids, 'assigning id', to_node)
                break

            # one of the lanelets has no more successors, the road has ended
            # todo: investigate handling of a subset of the slice lanelets having no successor
            print("Slice lanelets ", slice_lanelet_ids)
            if not all([slice_lanelet_id[0] for slice_lanelet_id in slice_lanelet_ids]):
                if display_debug:
                    print('No lanelets were found while following slice', direction, 'at all')

                to_node = self._get_running_node_id()
                break
            print('Checked for holes ', [slice_lanelet_id[0] for slice_lanelet_id in slice_lanelet_ids])
            overlapping_lanelet_ids = self._check_overlapping_slice_lanelets(slice_lanelet_ids,
                                                                             display_debug=display_debug)
            # we have found an overlap
            if len(overlapping_lanelet_ids) != 0:
                to_node = self._get_running_node_id()
            if display_debug:
                print('Followed', direction, 'to the slice:', slice_lanelet_ids, 'junction found:', junction_found)
                print('Total edge lanelets:', edge_lanelet_ids)
                print('Overlapping lanelet ids found:', overlapping_lanelet_ids)

        print('Slice lanelet ids ', slice_lanelet_ids)
        return to_node, slice_lanelet_ids

    def _generate_sumo_node(self, node_id, node_lanelet_ids, display_debug=False):
        if display_debug:
            print('Creating SUMO node from_lanelet_ids', node_lanelet_ids, 'with ID', node_id)

        overlapping_lanelet_ids = []
        for slice_lanelets in node_lanelet_ids:
            if len(slice_lanelets) > 0:
                for slice_lanelet_id in slice_lanelets:
                    # mark new lanelets as explored
                    self.explored_lanelet_ids.add(slice_lanelet_id)
                    overlapping_lanelet_ids.append(slice_lanelet_id)
        explored_overlapping_lanelet_ids = set(overlapping_lanelet_ids)

        # internal and incoming lanes of the node
        internal_lanes = []

        while len(overlapping_lanelet_ids) > 0:
            print('Overlapping lanelet IDs: ', overlapping_lanelet_ids)
            overlapping_lanelet_id = overlapping_lanelet_ids.pop()
            if overlapping_lanelet_id not in explored_overlapping_lanelet_ids:
                additional_not_explored_lanelet_ids = self._find_overlapping_lanelets(
                    self.lanelet_network.find_lanelet_by_id(overlapping_lanelet_id),
                    display_debug=display_debug)
                for additional_lanelet_id in additional_not_explored_lanelet_ids:
                    if additional_lanelet_id not in self.explored_lanelet_ids:
                        overlapping_lanelet_ids.add(additional_lanelet_id[0])
            explored_overlapping_lanelet_ids.add(overlapping_lanelet_id)
            self.explored_lanelet_ids.add(overlapping_lanelet_id)

        if display_debug:
            self._draw_lanelets(node_lanelet_ids, 'Lanelets of node with ID '+str(node_id))

        # convert CR lanelets to sumo lanes
        converted_lanelet_ids = set()
        for node_lanelet_id in explored_overlapping_lanelet_ids:
            if node_lanelet_id in converted_lanelet_ids:
                continue
            elif node_lanelet_id is None:
                print('Skipping empty nodelet assigned to node')
                continue
            sumo_lane_lanelet_ids = [node_lanelet_id]
            if len(self.lanelet_network.find_lanelet_by_id(node_lanelet_id).successor) > 0:
                next_id = self.lanelet_network.find_lanelet_by_id(node_lanelet_id).successor[0]
            else:
                next_id = None
            # if necessary, merge chains of successive lanelets to a single SUMO Lane
            # TODO: splits could occur in the Node! currently, this will ignore cases where we have multiple and just assume there is one only
            while next_id in explored_overlapping_lanelet_ids:
                sumo_lane_lanelet_ids.append(next_id)
                converted_lanelet_ids.add(next_id)
                next_id = self.lanelet_network.find_lanelet_by_id(next_id).successor[0]

            if len(self.lanelet_network.find_lanelet_by_id(node_lanelet_id).predecessor) > 0:
                predecessor_id = self.lanelet_network.find_lanelet_by_id(node_lanelet_id).predecessor[0]
            else:
                predecessor_id = None
            # if necessary, merge chains of successive lanelets to a single SUMO Lane
            # TODO: splits could occur in the Node! currently, this will ignore cases where we have multiple and just assume there is one only
            while predecessor_id in explored_overlapping_lanelet_ids:
                sumo_lane_lanelet_ids = [predecessor_id] + sumo_lane_lanelet_ids
                converted_lanelet_ids.add(predecessor_id)
                predecessor_id = self.lanelet_network.find_lanelet_by_id(predecessor_id).predecessor[0]

            # todo: investigate whether edge identifier has any significance here
            # TODO: investigate how to assign to NODES, not EDGE
            #internal_lanes.append(self._convert_cr_ids_to_sumo_lane_in_edge(sumo_lane_lanelet_ids))

        # todo: investigate whether incLanes is used anywhere
        # todo: set coordinate correctly (center of lanelets?)
        return Node(id=node_id, type=self.node_type, incLanes=[], intLanes=internal_lanes, coord=[0, 0])

    def _convert_cr_ids_to_sumo_lane_in_edge(self, cr_lanelet_ids, edge_id, display_debug=False):
        # the assigned speed limit will be the lowest speed limit of all lanelets assigned to the edge
        lane_speed_limit = min([self.lanelet_network.find_lanelet_by_id(id).speed_limit for id
                                in cr_lanelet_ids])
        if display_debug:
            print('Smallest lanelet speed limit found in merged lane:', lane_speed_limit)
        merged_lanelet = self._merge_lane_lanelets(cr_lanelet_ids, direction='forward')
        # todo: handle this better? Assumes a fixed lane width for now over the entire segment
        lane_width = np.linalg.norm(merged_lanelet.left_vertices[0] - merged_lanelet.right_vertices[0])
        # todo: calculate lane width
        if display_debug:
            print('Adding lane with speed limit', lane_speed_limit, ', distance', merged_lanelet.distance[-1], 'and width',
                  lane_width, 'to edge with ID', edge_id)
        # todo: investigate meaning of the allow/disallow setting
        # todo: investigate whether the distance setting is correct
        return Lane(edge=self.sumo_edges[edge_id], speed=lane_speed_limit, length=merged_lanelet.distance[-1],
                    width=lane_width, allow=None, disallow=None)

    # returns node ids if a slice has been previously explored, otherwise will return None
    def _get_slice_node_id(self, slice_lanelet_ids):
        # todo: throw an error if not all slice lanelet ids are in the node or add them to the node
        if any(slice_lanelet_id in self.lanelet_to_SUMO_node_map for slice_lanelet_id in slice_lanelet_ids):
            return self.lanelet_to_SUMO_node_map[slice_lanelet_ids[0]]
        else:
            return None

    def _get_running_node_id(self):
        node_id = self.running_node_id
        self.running_node_id += 1
        return node_id

    def _get_running_edge_id(self):
        edge_id = self.running_edge_id
        self.running_edge_id += 1
        return edge_id

    def _merge_lane_lanelets(self, lane_lanelet_ids, direction):
        # merge commonroad lanelets consituting a sumo lane to a single lanelet which can be converted more easily
        # returns a Lanelet object

        if direction not in ['forward', 'backward']:
            raise ValueError('Invalid direction provided in follow_slice: '+str(direction))

        if len(lane_lanelet_ids) == 0:
            raise Exception('Empty lane id container provided to merge function')
        elif len(lane_lanelet_ids) == 1:
            return self.lanelet_network.find_lanelet_by_id(lane_lanelet_ids[0])
        elif len(lane_lanelet_ids) == 2:
            return self.lanelet_network.lanelets[0].merge_lanelets(
                self.lanelet_network.find_lanelet_by_id(lane_lanelet_ids[0]),
                self.lanelet_network.find_lanelet_by_id(lane_lanelet_ids[1]))
        else:
            merged_lanelet = self.lanelet_network.find_lanelet_by_id(lane_lanelet_ids[0])
            for lanelet_id in lane_lanelet_ids[1:]:
                if direction == 'forward':
                    print('merging lanelet FORWARD, id: predecessor (merged_lanelet): ', merged_lanelet.lanelet_id,
                          'successor', merged_lanelet.successor, 'successor to be merged: ',
                          lanelet_id, 'predecessors of successor',
                          self.lanelet_network.find_lanelet_by_id(lanelet_id).predecessor, 'successor of successor',
                          self.lanelet_network.find_lanelet_by_id(lanelet_id).successor)
                    successor_of_merged = self.lanelet_network.find_lanelet_by_id(lanelet_id).successor
                    merged_lanelet = self.lanelet_network.lanelets[0].merge_lanelets(merged_lanelet,
                                                                                     self.lanelet_network.find_lanelet_by_id(lanelet_id))
                    merged_lanelet._successor = successor_of_merged
                elif direction == 'backward':
                    print('merging lanelet BACKWARD, id: successor (merged_lanelet): ', merged_lanelet.lanelet_id,
                          'predecessor', merged_lanelet.predecessor, 'predecessor to be merged: ',
                          lanelet_id, 'successor of predecessor',
                          self.lanelet_network.find_lanelet_by_id(lanelet_id).predecessor, 'successor of successor',
                          self.lanelet_network.find_lanelet_by_id(lanelet_id).successor)
                    predecessor_of_merged = self.lanelet_network.find_lanelet_by_id(lanelet_id).predecessor
                    merged_lanelet = self.lanelet_network.lanelets[0].merge_lanelets(self.lanelet_network.find_lanelet_by_id(lanelet_id),
                                                                                     merged_lanelet)
                    merged_lanelet._predecessor = predecessor_of_merged
            return merged_lanelet

    def _calc_node_center(self, node_lanelet_ids):
        node_center = np.zeros(2)
        for node_lanelet_id in node_lanelet_ids:
            node_lanelet_center = self.lanelet_network.find_lanelet_by_id(node_lanelet_id).convert_to_polygon().\
                                    shapely_object.centroid
            node_center += np.array(node_lanelet_center)

        node_center /= len(node_lanelet_ids)
        return node_center[0], node_center[1]

    def _calc_slice_lanelets(self, start_lanelet):
        edge_ids = set()
        edge_ids.add(start_lanelet.lanelet_id)

        left_search_lanelet = start_lanelet
        right_search_lanelet = start_lanelet
        while left_search_lanelet.adj_left is not None and left_search_lanelet.adj_left_same_direction:
            left_search_lanelet = self.lanelet_network.find_lanelet_by_id(left_search_lanelet.adj_left)
            edge_ids.add(left_search_lanelet.lanelet_id)

        while right_search_lanelet.adj_right is not None and right_search_lanelet.adj_right_same_direction:
            right_search_lanelet = self.lanelet_network.find_lanelet_by_id(right_search_lanelet.adj_right)
            edge_ids.add(right_search_lanelet.lanelet_id)

        return edge_ids

    def _check_overlapping_slice_lanelets(self, slice_lanelet_ids, display_debug=False):
        overlapping_lanelet_ids = set()

        for slice_lanelet_id_list in slice_lanelet_ids:
            slice_lanelet_id = slice_lanelet_id_list[0]
            print('Checking slice lanelet id', slice_lanelet_id)
            # means there was a junction here or it has ended
            if not slice_lanelet_id:
                continue

            edge_lanelet = self.lanelet_network.find_lanelet_by_id(slice_lanelet_id)
            current_overlapping_ids = self._find_overlapping_lanelets(edge_lanelet, display_debug=display_debug)
            if display_debug:
                print('For edge lanelet with id: ' + str(slice_lanelet_id) +
                      ' the following overlapping lanelets were found ' + str(current_overlapping_ids))
            for overlapping_id in current_overlapping_ids:
                overlapping_lanelet_ids.add(overlapping_id)

        if display_debug:
            print('For slice :', slice_lanelet_ids, 'found the following overlapping lanelet IDs:',
                  overlapping_lanelet_ids)
        # convert it to a list (slice format)
        overlapping_lanelet_ids = list(overlapping_lanelet_ids)
        return overlapping_lanelet_ids

    def _find_overlapping_lanelets(self, lanelet, display_debug=False):
        overlapping_lanelet_ids = set()
        lanelet_polygon = lanelet.convert_to_polygon().shapely_object

        # shrink by a small offset in order to prevent false collision detections with adjacent lanelets
        # TODO: increase offset as some overlapping geometry is still not found
        lanelet_polygon = shapely.affinity.scale(lanelet_polygon, xfact=0.95, yfact=0.95)

        for net_lanelet in self.lanelet_network.lanelets:
            if lanelet.lanelet_id == net_lanelet.lanelet_id:
                continue

            if lanelet_polygon.intersects(net_lanelet.convert_to_polygon().shapely_object):
                if display_debug:
                    print('Checked lanelet ' + str(lanelet.lanelet_id) + ' overlaps with lanelet with id: ' +
                          str(net_lanelet.lanelet_id))
                    plt.figure(figsize=(25, 25))
                    plt.gca().set_aspect('equal')
                    plt.title('Found intersection between IDs ' + str(lanelet.lanelet_id) + ' and ' +
                              str(net_lanelet.lanelet_id))
                    print('Checked lanelet ' + str(lanelet.lanelet_id) + ' overlaps with lanelet with id: ' +
                          str(net_lanelet.lanelet_id))
                    draw_object(lanelet)
                    draw_object(net_lanelet)
                    shrunk_polygon_patch = PolygonPatch(lanelet_polygon, fc='green')
                    comparison_polygon_patch = PolygonPatch(net_lanelet.convert_to_polygon().shapely_object, fc='blue')
                    plt.axes().add_patch(shrunk_polygon_patch)
                    plt.axes().add_patch(comparison_polygon_patch)
                    plt.gca().autoscale_view()
                    plt.show()
                overlapping_lanelet_ids.add(net_lanelet.lanelet_id)
        return overlapping_lanelet_ids

    def _draw_lanelets(self, lanelet_ids, title='lanelets'):
        print('Drawing lanelet ids ', lanelet_ids)
        plt.figure(figsize=(25, 25))
        plt.gca().set_aspect('equal')
        plt.title(title)
        for slide_ids in lanelet_ids:
            for lanelet_id in slide_ids:
                if lanelet_id is not None:
                    draw_object(self.lanelet_network.find_lanelet_by_id(lanelet_id))
        plt.gca().autoscale_view()
        plt.show()

    def _generate_cr_lane_ids(self, net):
        """ generates CommonRoad IDs for all lanes in the SUMO Network"""
        for e in net.getEdges():
            for l in e.getLanes():
                if e.isSpecial():
                    self._create_cr_id('lane_special', l.getID())
                else:
                    self._create_cr_id('lane_ext', l.getID())

    # def _generate_sumo_node_ids(self, drivable_network):
    #     """ generates Sumo IDs for all nodes in the CommonRoad Network"""
    #     # CURRENTLY NOT USED, JUST USING CR IDS DIRECTLY
    #     for node_id in drivable_network.get_network_graph():
    #         self._create_sumo_id(node_id)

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

    # def _create_sumo_id(self, cr_id):
    #
    #     sumo_id = generate_sumo_id(cr_id)
    #     self.ids_sumo2cr['all_ids'][sumo_id] = cr_id

