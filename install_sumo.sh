#!/bin/bash
cat << EOF
Script to prepare SUMO using docker

Step 1: Check already installed SUMO

    Check for previously installed versions


Step 2: Providing sumo through docker
    
    sudo curl -sSL https://get.docker.com/ | sh  
    (sudo apt-get install docker -> package docker actually refers to a GUI application, not the beloved DevOps tool we ve come out to look for)
    
    (execute these commands from the sumo-interface folder)
 
    (create a docker volume which allows to share data between host and docker container):
    sudo docker volume create --name sumo --opt type=none --opt device=$PWD/sumo --opt o=bind
    
    (pull them image from dockerhub):
    sudo docker pull peterkocsistum/sumo
    sudo docker build $PWD/docker -t sumo

    mkdir sumo

    (build the container from image and expose data from sumo directory to sumo volume):
    sudo docker run --name sumo -v sumo:/home/sumo sumo


Step 3: Local configurations

    copy the file pathConfig_DEFAULT.py and rename it to pathConfig.py. Set path of sumo binary according to your local configuration. Should look like this: /path/to/this/folder/sumo/bin/sumo

    (add SUMO_HOME to environmental variables):
    Open up a new command line in your home directory and open the file .bashrc with the texteditor of your choice. Then create environmental variable SUMO_HOME=/path/to/sumo

EOF

display_usage() 
{ 
    echo "Usage:"
    echo "sudo bash $0 --version <image_version>"
} 

successfully_parsed=true

# Checking for privilege
if [[ $UID != 0 ]]; then
    echo "This script requires super-user privileges." 
    successfully_parsed=false
fi

while [[ $# -gt 0 ]]
do
    key="$1"

    case $key in
        --version)
        DESIRED_IMAGE_TAG="$2"
        shift # past argument
        shift # past value
        ;;
        *)    # unknown option
        echo "Unknown option $key"
        shift # past argument
        successfully_parsed=false
        ;;
    esac
done

if [ -z "$DESIRED_IMAGE_TAG" ]; then 
    echo "Missing argument --version"
    successfully_parsed=false
fi

if ! $successfully_parsed; then
    display_usage
    exit 1
fi

echo "Sumo version to be used: $DESIRED_IMAGE_TAG"

######################## SUMO SETUP ########################

### Step 1: Check already installed SUMO

# Check SUMO_HOME
. ~/.profile # Load the environment
SUMO_BASE=$PWD/sumo
echo "Checking already installed SUMO"
if [ -d "$SUMO_BASE" ]; then
    echo "Already installed SUMO has been found under $SUMO_BASE"
    if [ -d "$SUMO_BASE/$DESIRED_IMAGE_TAG" ]; then
        echo "SUMO version $DESIRED_IMAGE_TAG already installed"
        while true; do
        read -p "Do you wish to reinstall it [y/n]? " yn
        case $yn in
            [Yy] ) break;;
            [Nn] ) exit;;
            * ) echo "Please answer [y] or [n].";;
        esac
        done
    else
        echo "SUMO $DESIRED_IMAGE_TAG has not been installed, installing now"
    fi    
else
    echo "SUMO has not been installed yet, installing now"
fi

######################## PREREQUISITES ########################

ubuntu_updated=false

update_ubuntu() 
{ 
    if ! $ubuntu_updated; then
        # Update Ubuntu box
        echo "Updating Ubuntu"
        yes | sudo apt update
        yes | sudo apt upgrade
        ubuntu_updated=true
        echo "Ubuntu updated"
    fi
} 

# Check for curl
echo "Checking Curl"
if [[ $(which curl) ]]; then
    echo "Curl found"
else
    echo "Installing Curl"
    update_ubuntu
    yes | sudo apt install curl
    if [ $? -eq 0 ]; then
        echo "Curl installed"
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
    update_ubuntu
    yes | sudo curl -sSL https://get.docker.com/ | sh  
    if [ $? -eq 0 ]; then
        echo "Docker installed"
    else
        echo "Could not install Docker" >&2
        exit 1
    fi
fi

######################## SUMO SETUP ########################

### Step 2: Providing sumo through docker

# Check container
DOCKERHUB_USERNAME=peterkocsistum # TODO: Change it to CommonRoad user
DOCKER_REPO_NAME=sumo
DOCKER_IMAGE_NAME=$DOCKERHUB_USERNAME/$DOCKER_REPO_NAME:$DESIRED_IMAGE_TAG
DOCKER_VOLUME_NAME=sumo-$DESIRED_IMAGE_TAG
DOCKER_CONTAINER_NAME=$DOCKER_VOLUME_NAME

SUMO_PATH=$SUMO_BASE/$DESIRED_IMAGE_TAG

echo "Check Docker container $DOCKER_CONTAINER_NAME"
if [ "$(sudo docker ps -q -f name=$DOCKER_CONTAINER_NAME)" ]; then
    echo "Running docker container with the same name found, stopping it"
    sudo docker stop $DOCKER_CONTAINER_NAME
        if [ $? -eq 0 ]; then
        echo "Docker container $DOCKER_CONTAINER_NAME stopped"
    else
        echo "Unable to stop the container!" >&2
        exit 1
    fi
else
    echo "There is no running container name $DOCKER_CONTAINER_NAME"
fi

if [ "$(sudo docker ps -q -f status=exited -f name=$DOCKER_CONTAINER_NAME)" ]; then
    echo "Stopped docker container with the same name found, removing it"
    sudo docker rm $DOCKER_CONTAINER_NAME
else
    echo "Docker container has not been built yet"
fi

# Create volume for the docker
echo "Checking Docker volume $DOCKER_VOLUME_NAME"
sudo docker volume inspect ${DOCKER_VOLUME_NAME} > /dev/null 2>&1
if [ $? -eq 0 ]; then
    echo "Docker volume $DOCKER_VOLUME_NAME already created, removing it"
    sudo docker volume rm ${DOCKER_VOLUME_NAME}
    if [ $? -eq 0 ]; then
        echo "Docker volume $DOCKER_VOLUME_NAME removed"
    else
        echo "Unable to remove the volume!" >&2
        exit 1
    fi
else
    echo "Docker volume has not been created yet"
fi

echo "Creating Docker volume $DOCKER_VOLUME_NAME"
sudo docker volume create --name $DOCKER_VOLUME_NAME --opt type=none --opt device=$SUMO_PATH --opt o=bind
if [ $? -eq 0 ]; then
    echo "Docker volume $DOCKER_VOLUME_NAME created"
else
    echo "Could not create Docker volume $DOCKER_VOLUME_NAME" >&2
    exit 1
fi

# Build the docker image, this step may be replaced by building from dockerhub in the future
echo "Checking Docker image $DOCKER_IMAGE_NAME"
sudo docker image inspect $DOCKER_IMAGE_NAME > /dev/null 2>&1
if [ $? -eq 0 ]; then
    echo "Docker image $DOCKER_IMAGE_NAME already built, removing it"
    sudo docker image rm $DOCKER_IMAGE_NAME
    if [ $? -eq 0 ]; then
        echo "Docker image $DOCKER_IMAGE_NAME removed"
    else
        echo "Unable to remove the image!" >&2
        exit 1
    fi
else
    echo "Docker image has not been built yet"
fi

echo "Pull Docker image $DOCKER_IMAGE_NAME from DockerHub"
sudo docker pull $DOCKER_IMAGE_NAME
if [ $? -eq 0 ]; then
    echo "Docker image $DOCKER_IMAGE_NAME pulled"
else
    echo "Could not pull Docker image $DOCKER_IMAGE_NAME" >&2
    exit 1
fi

# Build the container from image and expose data from $SUMO_PATH directory to sumo:tag volume
if [ -d "$SUMO_PATH" ]; then
    echo "$SUMO_PATH folder already exists, removing it"
    sudo chmod 777 $SUMO_PATH
    rm -r $SUMO_PATH
    if [ $? -eq 0 ]; then
        echo "$SUMO_PATH folder removed"
    else
        echo "Could not remove $SUMO_PATH folder" >&2
        exit 1
    fi
fi

echo "Creating $SUMO_PATH folder"
mkdir --parents $SUMO_PATH
echo "$SUMO_PATH folder created"

echo "Build the container"
sudo docker run --name $DOCKER_CONTAINER_NAME -v $DOCKER_VOLUME_NAME:/home/sumo $DOCKER_IMAGE_NAME
if [ $? -eq 0 ]; then
    echo "Docker container $DOCKER_CONTAINER_NAME built"
else
    echo "Could not build Docker container $DOCKER_CONTAINER_NAME" >&2
    exit 1
fi

######################## LOCAL SETUP ########################

### Step 3: Local configurations

# Create pathConfig.py
echo "Creating pathConfig.py from DEFAULT config"
cp pathConfig_DEFAULT.py pathConfig.py

search="SUMO_BINARY = '/home/user/sumo/bin/sumo'"
replace="SUMO_BINARY = '$SUMO_PATH/bin/sumo'"
sed -i "s+${search}+${replace}+g" pathConfig.py
if [ $? -eq 0 ]; then
    echo "SUMO_BINARY has been set"
else
    echo "Could not set SUMO_BINARY in pathConfig.py" >&2
    exit 1
fi

search="SUMO_VERSION = ''"
replace="SUMO_VERSION = '$DESIRED_IMAGE_TAG'"
sed -i "s+${search}+${replace}+g" pathConfig.py
if [ $? -eq 0 ]; then
    echo "SUMO_VERSION has been set"
else
    echo "Could not set SUMO_VERSION in pathConfig.py" >&2
    exit 1
fi
echo "Config pathConfig.py created"

remove_environment_variable()
{
    local variable_to_remove="$1"
    if [ -z $variable_to_remove ]; then
        echo "Environment variable name not defined, can't remove"
        exit 1
    fi

    echo "Checking $variable_to_remove environment variable"
    if [ "$(echo ${!variable_to_remove})" ]; then
        echo "Already defined $variable_to_remove has been found: ${!variable_to_remove}, removing it"
        
        environment_files=( /etc/environment ~/.bashrc ~/.profile )
        for environment_file in "${environment_files[@]}"; do 
            echo "Checking $environment_file"
            if [[ "$(grep $variable_to_remove $environment_file)" ]]; then
                echo "$variable_to_remove definition found in $environment_file, removing it"
                sudo sed -i "/^.*$variable_to_remove/d" $environment_file
                if [[ "$(grep $variable_to_remove $environment_file)" ]]; then
                    echo "Could not remove $variable_to_remove definition from $environment_file" >&2
                    exit 1
                else
                    echo "$variable_to_remove defintion has been removed form $environment_file"
                fi
            else
                echo "File $environment_file does not define $variable_to_remove"
            fi
        done
    else
        echo "$variable_to_remove has not been defined yet"
    fi
}

# Check SUMO_HOME and SUMO_BASE environment variable
remove_environment_variable "SUMO_HOME"
remove_environment_variable "SUMO_BASE"

# Add SUMO_HOME and SUMO_BASE to environment variables
echo "Adding SUMO_HOME to enviroment variables"
echo "export SUMO_HOME=$SUMO_PATH" >> ~/.profile

echo "Adding SUMO_BASE to enviroment variables"
echo "export SUMO_BASE=$SUMO_BASE" >> ~/.profile

# Refreshing the environment
export SUMO_HOME=$SUMO_PATH
export SUMO_BASE=$SUMO_BASE

check_environment_variable()
{
    local variable_to_check="$1"
    if [ -z $variable_to_check ]; then
        echo "Environment variable name not defined, can't check"
        exit 1
    fi

    if [[ "$(grep $variable_to_check ~/.profile)" ]]; then
        echo "$variable_to_check defined for the shells in ~/.profile as ${!variable_to_check}"
    else
        echo "Could not define $variable_to_check environment variable for the shells in ~/.profile" >&2
        exit 1
    fi
}

check_environment_variable "SUMO_HOME"
check_environment_variable "SUMO_BASE"

exit 0