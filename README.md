Masters practical course 'Motion Planning for Autonomous Vehicles' 
Group 'Prediction of Traffic Participants with Integration of SUMO'
Group members: Lisa Buchner, Lea Rehm, Sayan Mitra 
Supervisor: Christina Miller

Prerequisites: Installation of SUMO, python 3.6, automated-driving framework, CommonRoad on the same level as this repository
for videos: Installation of ffmpeg (recommand using "conda install ffmpeg" in conda virtual environment commonroad-py36)

1. Add the project directory to the project interpreter
2. Add subdirectory 'sumo' from this project to project interpreter
3. Add SUMO tools (e.g. /usr/share/sumo/tools) path to project interpreter
4. Customize the var_dict.py
    Add your working path, installation directory of sumo, ...
5. If you want to color the ego trajectory differently, add the code explained in color_ego_vehicle.txt to the automated-driving framework. Be aware that every vehicle starting with number 4 will be colored differently as this is our convention for ego vehicles. If you use it without our framework, you should remove it.


Ready to run scripts using our interface:
1. use_net_converter.py
2. use_interface.py
3. create_videos.py
4. test/network_test.py


For more detailed instructions on how to use this interface, please read the report of this project.
