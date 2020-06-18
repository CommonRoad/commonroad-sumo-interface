import os 
import sys

# make sure $SUMO_HOME is in system pat
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    if not tools in sys.path:
        sys.path.append(tools)
else:
    sys.exit("please declare environment variable 'SUMO_HOME' to point at the path of your SUMO installation.")