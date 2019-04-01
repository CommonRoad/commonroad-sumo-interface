Prerequisites: Installation of SUMO, python 3.6, commonroad root in the same project folder as this repository
for videos: Installation of ffmpeg (recommand using "conda install ffmpeg" in conda virtual environment commonroad-py36)

# Install adapted sumo repository for smooth lane changes
1. Install customized sumo repository for smooth lane changes
```console
git clone https://gitlab.lrz.de/ge36pob/sumo.git
cd sumo
git checkout smooth-lane-change
```

2. build sumo (for more details and options see https://sumo.dlr.de/wiki/Installing/Linux_Build):
```console
mkdir build
cmake ..
make -j8
```

# Configure SUMO interface
1. copy the file `pathConfig_DEFAULT.py` and rename it to `pathConfig.py`
2. set all paths in `pathConfig.py` according to your local configuration
3. Add subdirectory 'sumo' from this project to project interpreter
4. Add path of SUMO tools of the customized sumo installation  (e.g. /home/user/Project/sumo/tools) to project interpreter

Ready to run scripts using the interface:
1. use_net_converter.py
2. use_interface.py
3. test/network_test.py

For more detailed instructions on how to use this interface, please read the report of this project.

use_interface.py has 4 options: 
1 Run next simulation step(y): choose the number of simulation step you want to have 
2 Show scenario(d): show the simulated scenario in the current step  
3 Net Only (r): show the scenario without traffic participants 
4 Video (v): make the simulation and record the corresponding video from the current time step. It can be called at any time step of the simulation
5 Stop simulation(x): exit the simulation


