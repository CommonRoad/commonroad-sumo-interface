from sumo2cr.cr2sumo_map.sumo_roadnet import RoadConverter
import params
import argparse
import os

scenario_file = os.path.join(os.path.dirname(__file__), '../../scenarios/simple_crossing/simple_crossing.cr.xml')
output_file="./scenarios/simple_crossing/simple_crossing_converted.cr.xml"

def conversion_str2bool(str_in):
    if str_in.lower() in ('CR2SUMO', 'cr2SUMO', 'cr2sumo'):
        return params.CR2SUMO
    elif str_in.lower() in ('SUMO2CR', 'SUMO2cr', 'sumo2cr'):
        return params.SUMO2CR
    else:
        raise argparse.ArgumentTypeError('Invalid conversion mode string input.')

road_converter = RoadConverter(scenario_file)

print('Writing output file')
road_converter.write_net(output_file)

