import os, sys, warnings
import matplotlib.pyplot as plt
from commonroad.visualization.draw_dispatch_cr import draw_object
from typing import List
import pathlib
import xml.etree.ElementTree as et
from xml.dom import minidom
from sumo2cr.interface.util import NetError
from sumo2cr.maps.util import get_scenario_name_from_netfile, convert_net_to_cr, generate_rou_file, add_params_in_rou_file
from sumo2cr.cr2sumo_map.cr2sumo import CR2SumoMapConverter
from pathConfig import DEFAULT_CFG_FILE
from commonroad.scenario.trajectory import State
from commonroad.scenario.lanelet import LaneletNetwork
from commonroad.common.util import Interval
from commonroad.common.file_reader import CommonRoadFileReader
import sumolib
import numpy as np

from sumo_config.default import SumoCommonRoadConfig as conf

__author__ = "Moritz Klischat"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Moritz Klischat"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Released"

if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")


class ScenarioWrapper:
    def __init__(self):
        self.scenario_name: str = ''
        self.net_file: str = ''
        self.cr_map_file: str = ''
        self.sumo_cfg_file = None
        self.ego_start_time: int = 0
        self.sumo_net = None
        self.lanelet_network: LaneletNetwork = None

    def initialize(self,scenario_name:str, sumo_cfg_file:str, cr_map_file:str, ego_start_time: int = None) -> None:
        """
        Initializes the ScenarioWrapper.

        :param scenario_name: the name of the scenario
        :param sumo_cfg_file: the .sumocfg file
        :param cr_map_file: the commonroad map file
        :param ego_start_time: the start time of the ego vehicle

        """
        self.scenario_name = scenario_name
        self.sumo_cfg_file = sumo_cfg_file
        self.net_file = self._get_net_file(self.sumo_cfg_file)
        self.cr_map_file = cr_map_file
        self.ego_start_time = ego_start_time
        self.lanelet_network = CommonRoadFileReader(self.cr_map_file).open_lanelet_network()
        # self.ids_sumo2cr, self.ids_cr2sumo = self.initialize_id_dicts(params.ID_DICT)
        # self.sumo_net = sumolib_net.readNet(self.net_file, withInternal=True)

    @classmethod
    def init_from_scenario(cls, scenario_name: str, ego_start_time:int =None) -> 'ScenarioWrapper':
        """
        Initializes the ScenarioWrapper according to the given scenario_name/ego_start_time and returns the ScenarioWrapper.
        :param cls:
        :param scenario_name: name of the scenario usef for the initialization.
        :param ego_start_time: the start time of the ego vehicle.

        """
        obj = cls()
        sumo_cfg_file = os.path.join(os.path.dirname(__file__), '../../scenarios/',scenario_name, scenario_name + '.sumo.cfg')
        cr_map_file = os.path.join(os.path.dirname(__file__), '../../scenarios/',scenario_name, scenario_name + '.cr.xml')
        if not os.path.exists(cr_map_file):
            warnings.warn('<ScenarioWrapper/init_from_scenario> CR file {} does not exist. Converting from .net.xml file.'
                          .format(cr_map_file),stacklevel=2)
            net_file = obj._get_net_file(sumo_cfg_file)
            convert_net_to_cr(net_file)
        obj.initialize(scenario_name,sumo_cfg_file,cr_map_file,ego_start_time)
        return obj

    @classmethod
    # only for cr_scenario automatic generation tool
    def init_from_scenario_new(cls, scenario_folder:str = None, scenario_name:str = None, ego_start_time=None) -> 'ScenarioWrapper':
        obj = cls()
        sumo_cfg_file = os.path.join(os.path.dirname(__file__), '../../../', scenario_folder, scenario_name + '.sumo.cfg')
        cr_map_file = os.path.join(os.path.dirname(__file__), '../../../', scenario_folder, scenario_name + '.cr.xml') # TODO: change to original xml file
        if not os.path.exists(cr_map_file):
            warnings.warn('<ScenarioWrapper/init_from_scenario> CR file {} does not exist. Converting from .net.xml file.'
                          .format(cr_map_file),stacklevel=2)
            net_file = obj._get_net_file(sumo_cfg_file)
            convert_net_to_cr(net_file)
        obj.initialize(scenario_name,sumo_cfg_file,cr_map_file,ego_start_time)
        return obj

    @classmethod
    def recreate_route_file(cls, sumo_cfg_file, dt:float, n_vehicles_max:int, max_veh_per_km:int, n_ego_vehicles:int,
                            ego_ids:List[int]=[], ego_start_time:int=0, departure_time_ego:int=0,
                            departure_interval_vehicles:Interval=Interval(0,conf.simulation_steps),veh_per_second=None,
                            fringe_factor:int=10000000, total_lane_length=None) -> 'ScenarioWrapper':
        """
        Creates new .rou.xml file and returns ScenarioWrapper. Assumes .cr.xml, .net.xml and .sumo.cfg file have already been created in scenario folder.

        :param sumo_cfg_file:
        :param n_vehicles_max:
        :param n_ego_vehicles:
        :param ego_ids:
        :param ego_start_time:
        :param departure_interval_vehicles:

        """
        sumo_scenario = cls()
        out_folder = os.path.dirname(sumo_cfg_file)
        net_file = sumo_scenario._get_net_file(sumo_cfg_file)
        scenario_name = get_scenario_name_from_netfile(net_file)
        generate_rou_file(net_file, dt, n_vehicles_max, max_veh_per_km, fringe_factor, departure_interval_vehicles, n_ego_vehicles, departure_time_ego, ego_ids, veh_per_second, total_lane_length, out_folder)

        cr_map_file = os.path.join(os.path.dirname(__file__), '../../scenarios/', scenario_name, scenario_name + '.cr.xml')

        sumo_scenario.initialize(scenario_name, sumo_cfg_file, cr_map_file, ego_start_time)
        return sumo_scenario

    @classmethod
    def init_from_cr_file(cls, cr_file, net_file, max_node_distance, overwrite_speed_limit, conf):
        """
        Convert CommonRoad xml to sumo net file.
        :param cr_file: path to the cr map file
        :param net_file: path to write the sumo net file
        :param max_node_distance: nodes that are closer than this value will be merged (value in meters)
        :param overwrite_speed_limit: if not None: overwrites all speedlimits with given value
        :param conf: configuration file for additional vehicle parameters
        :return:total length of all lanes, conversion_possible
        """
        cr2sumo_converter = CR2SumoMapConverter.from_file(cr_file, max_node_distance, overwrite_speed_limit, conf)
        total_lanes_length = cr2sumo_converter.convert_net()
        cr2sumo_converter.write_net_new(net_file)
        # Write final net file
        print('write map to path', net_file)
        conversion_possible = cr2sumo_converter.merge_files(net_file, cleanup=False)
        if not conversion_possible:
            warnings.warn('Conversion to net file failed!')

        return total_lanes_length, conversion_possible

    @classmethod
    def init_from_net_file(cls, net_file: str, dt:float, n_vehicles_max:int, max_veh_per_km:int, n_ego_vehicles:int,
                           ego_ids:List[int]=[], ego_start_time:int=0, departure_time_ego:int=0,
                           departure_interval_vehicles:Interval=Interval(0,conf.simulation_steps),
                           veh_per_second=None, scenario_folder:str=None, fringe_factor: float = 10000000,
                           veh_distribution:dict=conf.veh_distribution, veh_params:dict=conf.veh_params,
                           driving_params:dict=conf.driving_params, total_lane_length:float=None,
                           cr_map_path:str=None) -> 'ScenarioWrapper':
        """
        Convert net file to CommonRoad xml and generate specific ego vehicle either by using generated vehicles and/or by initial states.

        :param net_file: path of .net.xml file
        :param dt: length of time step
        :param n_vehicles_max: max number of vehicles
        :param max_veh_per_km: max number of vehicles per km
        :param n_ego_vehicles: total number of ego vehicles that are generated
        :param ego_ids: if specified, vehicle with given id from .rou file is marked as ego_vehicle
        :param ego_start_time: the starting time of ego vehicles
        :param departure_time_ego: interval of departure times for ego vehicles
        :param departure_interval_vehicles: interval of departure times for vehicles
        :param veh_per_second: number of vehicle departures per second
        :param scenario_folder: folder that contains all scenario folders. If not given, use commonroad-sumo-interface/scenarios/scenario_name
        :param fringe_factor: probability that vehicles will start at the fringe of the network (edges without
        predecessor), and end at the fringe of the network (edges without successor).
        :param veh_distribution: probability distribution of different vehicle types
        :param veh_params: parameters to define vehicle attributes when generating sumo traffic
        :param driving_params: parameters to influence driving behaviors when generating sumo traffic
        :param total_lane_length: total road length of the sumo map, automated calculated from cr to sumo map conversion
        :param cr_map_path: optionally specify commonroad map
     
        """
        assert len(ego_ids) <= n_ego_vehicles, "total number of given ego_vehicles must be <= n_ego_vehicles, but {}not<={}"\
            .format(len(ego_ids),n_ego_vehicles)
        assert n_ego_vehicles <= n_vehicles_max

        if scenario_folder is None:
            scenario_folder = os.path.join(os.path.dirname(__file__), '../../scenarios')

        sumo_scenario = cls()
        scenario_name = get_scenario_name_from_netfile(net_file)
        out_folder = os.path.join(scenario_folder,scenario_name)
        pathlib.Path(out_folder).mkdir(parents=False, exist_ok=True)

        # create files
        if cr_map_path is None:
            cr_map_path = convert_net_to_cr(net_file, out_folder)

        add_file = sumo_scenario.generate_add_file(scenario_name, out_folder, veh_distribution, veh_params, driving_params)
        rou_file = generate_rou_file(net_file, dt, n_vehicles_max, max_veh_per_km, fringe_factor, departure_interval_vehicles,
                                     n_ego_vehicles, departure_time_ego, ego_ids, veh_per_second, total_lane_length, out_folder)
        sumo_cfg_file = sumo_scenario.generate_cfg_file(scenario_name, out_folder)

        sumo_scenario.initialize(scenario_name,sumo_cfg_file,cr_map_path,ego_start_time)
        return sumo_scenario

    @staticmethod
    def generate_add_file(scenario_name:str, output_folder:str, veh_distribution:dict, veh_params:dict, driving_params:dict) -> str:
        """
        Generate additional file for sumo scenario to define attributes of different vehicle types.
        :param scenario_name: name of the scenario used for the cfg file generation.
        :param output_folder: the generated add file will be saved here
        :param veh_distribution: probability distribution of different vehicle types
        :param veh_params: parameters to define vehicle attributes when generating sumo traffic
        :param driving_params: parameters to influence driving behavior when generating sumo traffic
        :return: additional file
        """
        add_file = os.path.join(output_folder, scenario_name + '.add.xml')

        # create file
        domTree = minidom.Document()
        additional_node = domTree.createElement("additional")
        domTree.appendChild(additional_node)
        vType_dist_node = domTree.createElement("vTypeDistribution")
        vType_dist_node.setAttribute("id", "DEFAULT_VEHTYPE")
        additional_node.appendChild(vType_dist_node)

        for veh_type, probability in veh_distribution.items():
            if probability != 0:
                vType_node = domTree.createElement("vType")
                vType_node.setAttribute("id", veh_type)
                vType_node.setAttribute("guiShape", veh_type)
                vType_node.setAttribute("vClass", veh_type)
                vType_node.setAttribute("probability", str(probability))
                for att_name, setting in veh_params.items():
                    att_value = setting[veh_type]
                    if type(att_value) is Interval:
                        att_value = np.random.uniform(att_value.start, att_value.end, 1)[0]
                        att_value = str("{0:.2f}".format(att_value))
                    else:
                        att_value = str(att_value)
                    vType_node.setAttribute(att_name, att_value)
                for att_name, value_interval in driving_params.items():
                    att_value = np.random.uniform(value_interval.start, value_interval.end, 1)[0]
                    vType_node.setAttribute(att_name, str("{0:.2f}".format(att_value)))
                vType_dist_node.appendChild(vType_node)
            #     print("The probability of the vehicle type %s is %s." % (veh_type, probability))
            # else:
            #     print("The probability of the vehicle type %s is 0." % veh_type)
        fileHandle = open(add_file, "w")
        domTree.documentElement.writexml(
            fileHandle, addindent="    ", newl="\n")
        fileHandle.close()
        print("Additional file written to %s" % add_file)

        return add_file

    @staticmethod
    def generate_cfg_file(scenario_name:str, output_folder:str) -> str:
        """
        Generates the configuration file according to the scenario name to the specified output folder.

        :param scenario_name: name of the scenario used for the cfg file generation.
        :param output_folder: the generated cfg file will be saved here

        :return: the path of the generated cfg file.
        """

        sumo_cfg_file = os.path.join(output_folder, scenario_name + '.sumo.cfg')
        tree = et.parse(os.path.join(os.path.dirname(__file__), '../../',DEFAULT_CFG_FILE),)
        tree.findall('*/net-file')[0].attrib['value'] = scenario_name + '.net.xml'
        tree.findall('*/route-files')[0].attrib['value'] = scenario_name + '.rou.xml'
        add_file = os.path.join(output_folder, scenario_name + '.add.xml')
        if os.path.exists(add_file):
            tree.findall('*/additional-files')[0].attrib['value'] = scenario_name + '.add.xml'
        for elem in tree.iter():
            if (elem.text):
                elem.text = elem.text.strip()
            if (elem.tail):
                elem.tail = elem.tail.strip()
        rough_string = et.tostring(tree.getroot(), encoding='utf-8')
        reparsed = minidom.parseString(rough_string)
        text = reparsed.toprettyxml(indent="\t",newl="\n")
        file = open(sumo_cfg_file, "w")
        file.write(text)

        return sumo_cfg_file

    def _get_net_file(self, sumo_cfg_file: str) -> str:
        """
        Gets the net file configured in the cfg file.

        :param sumo_cfg_file: SUMO config file (.sumocfg)

        :return: net-file specified in the config file
        """
        if not os.path.isfile(sumo_cfg_file):
            raise ValueError("File not found: {}. Maybe scenario name is incorrect.".format(sumo_cfg_file))
        tree = et.parse(sumo_cfg_file)
        file_directory = os.path.dirname(sumo_cfg_file)
        # find net-file
        all_net_files = tree.findall('*/net-file')
        if len(all_net_files) != 1:
            raise NetError(len(all_net_files))
        return os.path.join(file_directory, all_net_files[0].attrib['value'])

    def print_lanelet_net(self, with_lane_id=True, with_succ_pred=False, with_adj=False, with_speed=False) -> None:
        """
        Prints the lanelet net.

        :param with_lane_id: if true, shows the lane id.
        :param with_succ_pred: if true, shows the successors and precessors.
        :param with_adj: if true, show the adjacent lanelets.
        :param with_speed: if true, shows the speed limit of the lanelt.

        """
        plt.figure(figsize=(25, 25))
        plt.gca().set_aspect('equal')
        draw_object(self.lanelet_network)
        k = len(self.lanelet_network.lanelets)
        # add annotations
        for l in self.lanelet_network.lanelets:
            # assure that text for two different lanelets starting on same position is placed differently
            print(l.lanelet_id)
            k = k - 1
            info = ''
            if with_lane_id:
                id = 'id: ' + str(l.lanelet_id)
                plt.text(l.center_vertices[0,0], l.center_vertices[0,1], id, zorder=100, size=8,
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
            plt.text(l.center_vertices[0, 0], l.center_vertices[0, 1], info, zorder=100, size=8,
                     verticalalignment='top')
        plt.show()