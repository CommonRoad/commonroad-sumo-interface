"""
Configuring paths for the sumo binaries
"""
import os

# set installation locations
SUMO_GUI_BINARY = os.path.join(os.environ['SUMO_HOME'], 'bin', 'sumo-gui')

# path to binary of adapted sumo repository (see readme)
SUMO_BINARY = os.path.join(os.environ['SUMO_HOME'], 'bin', 'sumo')

# by default port 8873 is used, you can modify the port number
TRACI_PORT = 8873

# default sumo configuration
DEFAULT_CFG_FILE = os.path.abspath(
    os.path.join(os.path.dirname(__file__), 'sumo_config', '.sumo.cfg'))
