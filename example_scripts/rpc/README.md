# CommonRoad-SUMO interface for interactive scenarios

This module contains a complete CommonRoad-SUMO interface. The SUMO simulator is executed in a Docker container, which is started automatically by the interface.

## Installation
### Prerequisites
- [Docker](https://docs.docker.com/engine/install/ubuntu/)
- Anaconda environment

Please follow the [postinstall instructions](https://docs.docker.com/engine/install/linux-postinstall/) as well, to ensure that **you can use the Docker without root privileges**.


## Install
Activate your Anaconda environment
```
conda activate cr37
```

Install the requierements
```
pip3 install -r ./requirements.txt
```


## Usage
Run the example script by running
```
python3 simulate_scenario.py a9
```