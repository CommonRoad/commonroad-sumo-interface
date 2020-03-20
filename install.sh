#!/bin/bash
cat << EOF
Script to prepare SUMO using docker

Step 1: Check already installed SUMO

    Check the SUMO_HOME environment variable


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

EOF


# Checking for privilege
if [[ $UID != 0 ]]; then
    echo "Please run this script with sudo:"
    echo "sudo bash $0 $*"
    exit 1
fi

######################## SUMO SETUP ########################

### Step 1: Check already installed SUMO

# Check SUMO_HOME
echo "Checking already installed SUMO"
if [ "$(echo $SUMO_HOME)" ]; then
    echo "Already installed SUMO has been found under $SUMO_HOME"
    while true; do
        read -p "Do you wish to reinstall it [y/n]? " yn
        case $yn in
            [Yy] ) break;;
            [Nn] ) exit;;
            * ) echo "Please answer [y] or [n].";;
        esac
    done
else
    echo "SUMO has not been installed yet, installing now"
fi

######################## PREREQUISITES ########################

# Update Ubuntu box
echo "Updating Ubuntu"
yes | sudo apt update
yes | sudo apt upgrade
echo "Ubuntu updated"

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

### Step 2: Providing sumo through docker

# Check container
echo "Check Docker container sumo"
if [ "$(sudo docker ps -q -f name=sumo)" ]; then
    echo "Running docker container with the same name found, stopping it"
    sudo docker stop sumo
        if [ $? -eq 0 ]; then
        echo "Docker container sumo stopped"
    else
        echo "Unable to stop the container!" >&2
        exit 1
    fi
else
    echo "There is no running container name sumo"
fi

if [ "$(sudo docker ps -q -f status=exited -f name=sumo)" ]; then
    echo "Stopped docker container with the same name found, removing it"
    sudo docker rm sumo
else
    echo "Docker container has not been built yet"
fi

# Create volume for the docker
echo "Checking Docker volume sumo"
sudo docker volume inspect sumo > /dev/null 2>&1
if [ $? -eq 0 ]; then
    echo "Docker volume sumo already created, removing it"
    sudo docker volume rm sumo
    if [ $? -eq 0 ]; then
        echo "Docker volume sumo removed"
    else
        echo "Unable to remove the volume!" >&2
        exit 1
    fi
else
    echo "Docker volume has not been created yet"
fi

echo "Creating Docker volume sumo"
sudo docker volume create --name sumo --opt type=none --opt device=$PWD/sumo --opt o=bind
if [ $? -eq 0 ]; then
    echo "Docker volume sumo created"
else
    echo "Could not create Docker volume sumo" >&2
    exit 1
fi

# Build the docker image, this step may be replaced by building from dockerhub in the future
echo "Checking Docker image sumo"
sudo docker image inspect sumo > /dev/null 2>&1
if [ $? -eq 0 ]; then
    echo "Docker image sumo already built, removing it"
    sudo docker image rm sumo
    if [ $? -eq 0 ]; then
        echo "Docker image sumo removed"
    else
        echo "Unable to remove the image!" >&2
        exit 1
    fi
else
    echo "Docker image has not been built yet"
fi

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
sudo docker run --name sumo -v sumo:/home/sumo sumo
if [ $? -eq 0 ]; then
    echo "Docker container sumo built"
else
    echo "Could not build Docker container sumo" >&2
    exit 1
fi

######################## LOCAL SETUP ########################

### Step 3: Local configurations

# Create pathConfig.py
echo "Creating pathConfig.py from DEFAULT config"

search=/home/user/sumo/bin/sumo
replace=$PWD/sumo/bin/sumo
sed 's:'"${search}"':'"${replace}"':g' pathConfig_DEFAULT.py > pathConfig.py
if [ $? -eq 0 ]; then
    echo "Config pathConfig.py has been created"
else
    echo "Could not create config pathConfig.py" >&2
    exit 1
fi

# Add SUMO_HOME to environmental variables
echo "Checking SUMO_HOME environment variable"
if [ "$(echo $SUMO_HOME)" ]; then
    echo "Already defined SUMO_HOME has been found: $SUMO_HOME, removing it"
    
    environment_files=( /etc/environment ~/.bashrc ~/.profile )
    for environment_file in "${environment_files[@]}"; do 
        echo "Checking $environment_file"
        if [[ "$(grep SUMO_HOME $environment_file)" ]]; then
            echo "SUMO_HOME definition found in $environment_file, removing it"
            sudo sed -i '/^.*SUMO_HOME/d' $environment_file
            if [[ "$(grep SUMO_HOME $environment_file)" ]]; then
                echo "Could not remove SUMO_HOME definition from $environment_file" >&2
                exit 1
            else
                echo "SUMO_HOME defintion has been removed form $environment_file"
            fi
        else
            echo "File $environment_file does not define SUMO_HOME"
        fi
    done
else
    echo "SUMO has not been defined yet, defining now"
fi

echo "Adding SUMO_HOME to enviroment variables"
echo "export SUMO_HOME=$PWD/sumo" >> /etc/environment
echo "export SUMO_HOME=$PWD/sumo" >> ~/.profile
echo "export SUMO_HOME=$PWD/sumo" >> ~/.bashrc

# Refreshing the environment
export SUMO_HOME="$PWD/sumo"
      
if [[ "$(grep SUMO_HOME /etc/environment)" ]]; then
    echo "SUMO_HOME defined globally in /etc/environmentas $SUMO_HOME"
else
    echo "Could not define SUMO_HOME environment variable globally in /etc/environment" >&2
    exit 1
fi

if [[ "$(grep SUMO_HOME ~/.profile)" ]]; then
    echo "SUMO_HOME defined for the shells in ~/.profile as $SUMO_HOME"
else
    echo "Could not define SUMO_HOME environment variable for the shells in ~/.profile" >&2
    exit 1
fi

if [[ "$(grep SUMO_HOME ~/.bashrc)" ]]; then
    echo "SUMO_HOME defined for the interactive shells in ~/.bashrc as $SUMO_HOME"
else
    echo "Could not define SUMO_HOME environment variable for the interactive shells in ~/.bashrc" >&2
    exit 1
fi

exit 0