import os
import matplotlib
matplotlib.use('TkAgg')
from sumo2cr.interface.sumo_simulation import SumoSimulation
from scenarios.traci_tls.scenario_config import Conf as conf               # please adapt to scenario
from commonroad.common.file_writer import CommonRoadFileWriter
from commonroad.common.file_writer import OverwriteExistingFile
from commonroad.common.file_reader import CommonRoadFileReader

# out_folder = scenario_folder + scenario_name
scenario_folder = "/home/d/sumo-interface/scenarios"                # please change path
scenario_name = "traci_tls"                                                # please adapt to scenario

sumo_sim = SumoSimulation()
sumo_sim.initialize(conf)

commonroad_scenarios = sumo_sim.commonroad_scenarios_all_time_steps()


# read an existing planning problem set from an cr file
# TODO: define planning problem for the sumo scenario itself
file_path = os.path.join(os.getcwd(), 'ZAM_Tutorial-1_1_T-1.xml')
scenario, planning_problem_set = CommonRoadFileReader(file_path).open()

author = 'Chuxuan Li'
affiliation = 'Technical University of Munich, Germany'
source = ''
tags = 'highway'
filename = scenario_name + '.commonroad.xml'


# write new scenario
commonroad_scenarios.benchmark_id = scenario_name
fw = CommonRoadFileWriter(commonroad_scenarios, planning_problem_set, author,
                          affiliation, source, tags)
#fw = CommonRoadFileWriter(commonroad_scenarios, planning_problem_set, author, affiliation, source, tags)

fw.write_to_file(filename, OverwriteExistingFile.ALWAYS)