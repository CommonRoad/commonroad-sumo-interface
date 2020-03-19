#!/bin/bash
:'
Script to prepare SUMO using docker


Step 1: providing sumo through docker
	
	sudo curl -sSL https://get.docker.com/ | sh  
	(sudo apt-get install docker -> package docker actually refers to a GUI application, not the beloved DevOps tool we ve come out to look for)
	
	(execute these commands from the sumo-interface folder)
 
	(create a docker volume which allows to share data between host and docker container):
	sudo docker volume create --name sumo --opt type=none --opt device=$PWD/sumo --opt o=bind
	
	(build the docker image, this step may be replaced by building from dockerhub in the future):
	sudo docker build $PWD/docker -t sumo

	mkdir sumo

	(build the container from image and expose data from sumo directory to sumo volume):
	sudo docker run --name sumo -v sumo:/home/sumo sumo


Step 2: local configurations

	copy the file pathConfig_DEFAULT.py and rename it to pathConfig.py. Set path of sumo binary according to your local configuration. Should look like this: /path/to/this/folder/sumo/bin/sumo

    (add SUMO_HOME to environmental variables):
    Open up a new command line in your home directory and open the file .bashrc with the texteditor of your choice. Then create environmental variable SUMO_HOME=/path/to/sumo

'

# Checking for privilege
if [[ $UID != 0 ]]; then
    echo "Please run this script with sudo:"
    echo "sudo bash $0 $*"
    exit 1
fi

# Update Ubuntu box
echo "Updating Ubuntu"
yes | sudo apt update
yes | sudo apt upgrade
echo "Ubuntu updated"

######################## PREREQUISITES ########################

# Check for curl
echo "Checking Curl"
if [[ $(which curl) ]]; then
    echo "Curl found"
else
    echo "Installing Curl"
    yes | sudo apt install curl
    if [ $? -eq 0 ]; then
        echo "Curl installed"
        exit 0
    else
        echo "Could not install Curl" >&2
        exit 1
    fi
fi

# Check for docker
echo "Checking Docker"
if [[ $(which docker) ]]; then
    echo "Docker found"
else
    echo "Installing Docker"
    yes | sudo curl -sSL https://get.docker.com/ | sh  
    if [ $? -eq 0 ]; then
        echo "Docker installed"
        exit 0
    else
        echo "Could not install Docker" >&2
        exit 1
    fi
fi

######################## SUMO SETUP ########################

### Step 1: Providing sumo through docker

# Create volume for the docker
if [[ $(sudo docker volume inspect sumo) ]]; then
    echo "Docker volume sumo already created. If you wish to replace it by a new one, first remove this volume by calling 'sudo docker volume rm sumo'"
else
# No output -> the volume has not been created yet
    echo "Creating Docker volume sumo"
    sudo docker volume create --name sumo --opt type=none --opt device=$PWD/sumo --opt o=bind
    if [ $? -eq 0 ]; then
        echo "Docker volume sumo created"
    else
        echo "Could not create Docker volume sumo" >&2
        exit 1
    fi
fi

# Build the docker image, this step may be replaced by building from dockerhub in the future
echo "Building Docker image sumo"
sudo docker build $PWD/docker -t sumo
if [ $? -eq 0 ]; then
    echo "Docker image sumo built"
else
    echo "Could not build Docker image sumo" >&2
    exit 1
fi

# Build the container from image and expose data from sumo directory to sumo volume
echo "Creating sumo folder"
if [ -d "$PWD/sumo" ]; then
    echo "Sumo folder already exists"
else
    sudo mkdir $PWD/sumo
    echo "Sumo folder created"
fi

echo "Build the container"
if [ "$(sudo docker ps -q -f name=sumo)" ]; then
    # cleanup
    echo "Running docker container with the same name found, stopping it"
    sudo docker stop sumo
fi

if [ "$(sudo docker ps -q -f status=exited -f name=sumo)" ]; then
    # cleanup
    echo "Stopped docker container with the same name found, removing it"
    sudo docker rm sumo
fi

sudo docker run --name sumo -v sumo:/home/sumo sumo
if [ $? -eq 0 ]; then
    echo "Docker container sumo built"
else
    echo "Could not build Docker container sumo" >&2
    exit 1
fi

######################## LOCAL SETUP ########################

### Step 2: Local configurations

# Create pathConfig.py
echo "Creating pathConfig.py from DEFAULT config"

search=/home/user/sumo/bin/sumo
replace=$PWD/sumo/bin/sumo
sed 's:'"${search}"':'"${replace}"':g' pathConfig_DEFAULT.py > pathConfig.py

echo "pathConfig.py created"

# Add SUMO_HOME to environmental variables
echo "Adding SUMO_HOME to enviromental variables"

echo "Checking SUMO_HOME : $SUMO_HOME"
if [[ "$(grep SUMO_HOME /etc/environment)" ]]; then
    echo "SUMO_HOME has already been defined, if you wish to change it, do it"
else
    echo "SUMO_HOME not defined yet, defining now"

    echo "export SUMO_HOME=$PWD/sumo" >> /etc/environment
    # Refreshing the environment
    export SUMO_HOME=$PWD/sumo
      
    if [[ "$(grep SUMO_HOME /etc/environment)" ]]; then
        echo "SUMO_HOME defined as $SUMO_HOME"
    else
        echo "Could not define SUMO_HOME environment variable" >&2
        exit 1
    fi
fi

exit 0