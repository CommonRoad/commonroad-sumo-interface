# SUMO - Commonroad Interface
Masters practical course 'Motion Planning for Autonomous Vehicles<br />
Group 'Prediction of Traffic Participants with Integration of SUMO'
<br />
Group members: Lisa Buchner, Lea Rehm, Sayan Mitra<br />
Supervisor: Christina Miller<br />
Current maintainer: Andong Tan

#### Prerequisites: Installation of proj, SUMO, python 3.6, automated-driving framework, CommonRoad on the same level as this repository. For videos: Installation of ffmpeg. Created videos will be saved in sumo-interface/videos

#### Install SUMO
1. build sumo (for more details and options see https://sumo.dlr.de/wiki/Installing/Linux_Build):
```console
mkdir build
cmake ..
make -j8
```

# Configure SUMO and local environment
1. copy the file `pathConfig_DEFAULT.py` and rename it to `pathConfig.py`. Add your working path, installation directory of sumo, ...
2. set all paths in `pathConfig.py` according to your local configuration
3. Add subdirectory 'sumo' from this project to project interpreter
4. Add path of SUMO tools of the customized sumo installation  (e.g. /home/user/Project/sumo/tools) to project interpreter

# Prerequisites for running SUMO-interface
2. If you want to color the ego trajectory differently, add the code explained in color_ego_vehicle.txt to the automated-driving framework. Be aware that every vehicle starting with number 4 will be colored differently as this is our convention for ego vehicles. If you use it without our framework, you should remove it.
3. To use smooth lane change model, add following into configuration of .sumo.cfg file of the wanted scenario

~~~~
<processing>
	<time-to-teleport value="-1"/>
	<lanechange-output value="output_lanechange.txt"/>
	<lanechange.duration value="10"/>
	<lanechange.smooth-change value="1"/>
</processing>
~~~~

4. Scenario folder name and sumo.cfg file name should be consistent(e.g. bolognaringway.sumo.cfg must be in bologna_ringway/bolognaringway.sumo.cfg)
5. check whether there is a SCENARIO_NAME.xodr, SCENARIO_NAME.sumo.cfg, SCENARIO_NAME.rou.xml, and SCENARIO_NAME.net.xml in every scenario.
6.  .xodr file can be downloaded from opendrive website or converted from .net.xml file using:
~~~~
netconvert -s map.net.xml --opendrive-output map.xodr
~~~~
This file is used to visualize the map without traffic participants
7. .sumo.cfg file can be created similar as traci_tls.sumo.cfg
8. .rou.xml can be created using:
~~~~
python2 /usr/share/sumo/tools/randomTrips.py -n map.net.xml -e 2 --route-file=map.rou.xml
~~~~
9. net.xml file can be created from Commonroad (later available) or Openstreetmap using
~~~~
netconvert --osm-files map.osm -o map.net.xml
~~~~
To get Openstreetmap .osm files please check the official website of Openstreetmap


#### Ready to run scripts using our interface:
##### 1. set parameters including scenario name, step length and plot size in config.py
##### 2. execute the "use_interface.py" script using
~~~~
python use_interface.py
~~~~

use_interface.py has 5 options:
1. Run next simulation step(y): run simulation steps you configured in config.py or manually choose the simulation step if 'simulation_step_in_command_line' is True in config.py
2. Show scenario(d): show the simulated scenario in the current step
3. Net Only (r): show the scenario without traffic participants
4. Video (v): record the video of the simulated process according to start and end step.
5. Stop simulation(x): exit the simulation

#### Trouble shooting:
1. Cannot find proj:
Proj installation using: sudo apt-get install libproj-dev.
If this step is forgotten and sumo is installed, first install proj, and ./configure && make then, make install.
2. sumo-gui not automatically installed:
First install fox toolkit, than use
~~~~
./configure --enable-gui
make && make install
~~~~
Otherwise the sumo-gui will not be installed.
