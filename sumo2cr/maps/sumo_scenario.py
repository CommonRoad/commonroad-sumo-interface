import os
import subprocess
from typing import List
import pathlib
import xml.etree.ElementTree as et
from xml.dom import minidom
from sumo2cr.interface.util import NetError
from pathConfig import DEFAULT_CFG_FILE
from commonroad.scenario.trajectory import State
from commonroad.common.util import Interval
from lxml import etree
from opendrive2lanelet.io.extended_file_writer import ExtendedCommonRoadFileWriter
from opendrive2lanelet.network import Network
from opendrive2lanelet.opendriveparser.parser import parse_opendrive

from config import conf

import os, sys

if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")

import sumolib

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
        out_folder = os.path.basename(os.path.dirname(net_file))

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


def generate_rou_file(net_file:str, n_vehicles_max:int, departure_time: Interval, n_ego_vehicles:int, ego_ids=None, out_folder:str=None) -> str:
    """
    Create route & trips files using randomTrips generator.
    :param net_file:
    :param n_vehicles_max:
    :param departure_time:
    :param out_folder:
    :return:
    """
    if out_folder is None:
        out_folder = os.path.basename(os.path.dirname(net_file))

    # filenames
    scenario_name = get_scenario_name_from_netfile(net_file)
    rou_file = os.path.join(out_folder, scenario_name + '.rou.xml')
    trip_file = os.path.join(out_folder, scenario_name + '.trips.xml')
    cfg_file = os.path.join(out_folder, scenario_name + '.sumo.cfg')
    # create route file
    departures_per_step = ((departure_time.end - departure_time.start) / n_vehicles_max)
    subprocess.call([os.path.join(os.environ['SUMO_HOME'],'tools/randomTrips.py'), '-n ' + net_file,
                     '-o ' + trip_file, '-r ' + rou_file, '-b ' + str(departure_time.start),
                     '-e ' + str(departure_time.end), '-p ' + str(departures_per_step),'--save-configuration', cfg_file])
    vehicles = sumolib.output.parse_fast(rou_file,'vehicle',['id','depart'])
    for veh in vehicles:
        i=9

    return rou_file


class SumoScenario:
    def __init__(self):
        self.scenario_name: str = None
        self.net_file: str = None
        self.rou_file: str = None
        self.cr_map_file: str = None
        self.sumo_cfg_file = None
        self.ego_start_time: int = 0

    def initialize(self,scenario_name,sumo_cfg_file,ego_start_time, n_ego_vehicles:int):
        self.scenario_name = scenario_name
        self.sumo_cfg_file = sumo_cfg_file
        self.net_file = self._get_net_file(self.sumo_cfg_file)

    @classmethod
    def recreate_route_file(cls,config_file, n_vehicles_max:int, n_ego_vehicles:int, ego_ids:List[int]=[],
                               initial_states:List[State]=None, ego_start_time:int=0,
                               departure_interval_vehicles:Interval=Interval(0,conf.simulation_steps)) -> 'SumoScenario':
        sumo_scenario = cls()
        out_folder = os.path.dirname(config_file)
        net_file = sumo_scenario._get_net_file(config_file)
        scenario_name = get_scenario_name_from_netfile(net_file)
        generate_rou_file(net_file,n_vehicles_max,departure_interval_vehicles,n_ego_vehicles,ego_ids,out_folder)

        sumo_scenario.initialize(scenario_name, config_file, ego_start_time, n_ego_vehicles)
        return sumo_scenario

    @classmethod
    def generate_from_net_file(cls, net_file: str, n_vehicles_max:int, n_ego_vehicles:int, ego_ids:List[int]=[],
                               initial_states:List[State]=None, ego_start_time:int=0,
                               departure_interval_vehicles:Interval=Interval(0,conf.simulation_steps), scenario_folder:str=None) -> 'SumoScenario':
        """
        Convert net file to CommonRoad xml and generate specify ego vehicle either by using generated vehicles and/or by initial states.
        :param net_file:
        :param n_ego_vehicles: total number of ego vehicles that are generated
        :param ego_id: if specified, vehicle with given id from .rou file is marked as ego_vehicle
        :param initial_state: List of initial states for ego vehicle
        :param scenario_folder: folder that contains all scenario folders. If not given, use folder from net_file
        :return:
        """
        assert len(ego_ids)+len(initial_states) <= n_ego_vehicles, "total number of given ego_vehicles must be <= n_ego_vehicles, but {}not<={}"\
            .format(len(ego_ids)+len(initial_states),n_ego_vehicles)
        assert n_ego_vehicles <= n_vehicles_max

        if scenario_folder is None:
            scenario_folder = os.path.join(os.path.dirname(__file__), '../../scenarios')

        sumo_scenario = cls()
        scenario_name = get_scenario_name_from_netfile(net_file)
        out_folder = os.path.join(scenario_folder,scenario_name)
        pathlib.Path(out_folder).mkdir(parents=False, exist_ok=True)

        convert_net_to_cr(net_file,out_folder)
        generate_rou_file(net_file,n_vehicles_max,departure_interval_vehicles,n_ego_vehicles,ego_ids,out_folder)
        sumo_cfg_file = sumo_scenario.generate_cfg_file(scenario_name,out_folder)

        sumo_scenario.initialize(scenario_name,sumo_cfg_file,ego_start_time,n_ego_vehicles)
        return sumo_scenario

    def generate_cfg_file(self, scenario_name, output_folder:str):
        sumo_cfg_file = os.path.join(output_folder, scenario_name + '.sumo.cfg')
        tree = et.parse(os.path.join(os.path.dirname(__file__), '../../',DEFAULT_CFG_FILE),)
        tree.findall('*/net-file')[0].attrib['value'] = scenario_name + '.net.xml'
        tree.findall('*/route-files')[0].attrib['value'] = scenario_name + '.rou.xml'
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

    def _get_net_file(self,config_file):
        """
        :param config_file: SUMO config file (.sumocfg)
        :return: net-file specified in the config file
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
