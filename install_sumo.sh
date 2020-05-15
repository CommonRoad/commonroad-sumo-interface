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

indent() {
  local indentSize=2
  local indent=1
  if [ -n "$1" ]; then indent=$1; fi
  pr -to $(($indent * $indentSize))
}

RED="\033[1;31m"
GREEN="\033[1;32m"
CYAN="\033[1;36m"
NOCOLOR="\033[0m"

step(){
    local step_msg="$1"
    if [ ! -z "$step_msg" ]; then
        echo -e "${CYAN}${step_msg}${NOCOLOR}"
    fi
}

fail() {
    local error_msg="$1"
    if [ -z "$error_msg" ]; then
        error_msg="Unknown error occured"
    fi

    echo -e "${RED}${error_msg}${NOCOLOR}" >&2 
    exit 1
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
    fail "Parsing error"
fi

echo "Sumo version to be used: $DESIRED_IMAGE_TAG"

######################## SUMO SETUP ########################

### Step 1: Check already installed SUMO

# Check SUMO_HOME
. ~/.profile # Load the environment
SUMO_BASE=$PWD/sumo
step "Checking already installed SUMO"
if [ -d "$SUMO_BASE" ]; then
    echo "Already installed SUMO has been found under $SUMO_BASE" | indent 2
    if [ -d "$SUMO_BASE/$DESIRED_IMAGE_TAG" ]; then
        echo "SUMO version $DESIRED_IMAGE_TAG already installed" | indent 2
        while true; do
        echo "Do you wish to reinstall it [y/n]?" | indent 2
        read -p "        " yn 
        case $yn in
            [Yy] ) break;;
            [Nn] ) exit;;
            * ) echo "Please answer [y] or [n]." | indent 4;; 
        esac
        done
    else
        echo "SUMO $DESIRED_IMAGE_TAG has not been installed, installing now" | indent 2
    fi    
else
    echo "SUMO has not been installed yet, installing now" | indent 2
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
step "Checking Curl"
if [[ $(which curl) ]]; then
    echo "Curl found" | indent 2
else
    echo "Installing Curl" | indent 2
    update_ubuntu | indent 2
    yes | sudo apt install curl | indent 2
    if [ $? -eq 0 ]; then
        echo "Curl installed" | indent 2
    else
        fail "Could not install Curl"
    fi
fi

# Check for docker
step "Checking Docker"
if [[ $(which docker) ]]; then
    echo "Docker found" | indent 2
else
    echo "Installing Docker" | indent 2
    update_ubuntu | indent 2
    yes | sudo curl -sSL https://get.docker.com/ | sh  | indent 2
    if [ $? -eq 0 ]; then
        echo "Docker installed" | indent 2
    else
        fail "Could not install Docker"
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

step "Check Docker container $DOCKER_CONTAINER_NAME"
if [ "$(sudo docker ps -q -a -f status=running -f name=$DOCKER_CONTAINER_NAME \
    && sudo docker ps -q -f status=paused -f name=$DOCKER_CONTAINER_NAME \
    && sudo docker ps -q -f status=restarting -f name=$DOCKER_CONTAINER_NAME)" ]; then
    echo "Running docker container with the same name found, stopping it" | indent 2
    sudo docker stop $DOCKER_CONTAINER_NAME | indent 2
        if [ $? -eq 0 ]; then
        echo "Docker container $DOCKER_CONTAINER_NAME stopped" | indent 2
    else
        fail "Unable to stop the container!"
    fi
else
    echo "There is no running container name $DOCKER_CONTAINER_NAME" | indent 2
fi

if [ "$(sudo docker ps -q -a -f name=$DOCKER_CONTAINER_NAME)" ]; then
    echo "Stopped docker container with the same name found, removing it" | indent 2
    sudo docker rm $DOCKER_CONTAINER_NAME | indent 2
else
    echo "Docker container has not been built yet" | indent 2
fi

# Create volume for the docker
step "Checking Docker volume $DOCKER_VOLUME_NAME"
sudo docker volume inspect ${DOCKER_VOLUME_NAME} > /dev/null 2>&1
if [ $? -eq 0 ]; then
    echo "Docker volume $DOCKER_VOLUME_NAME already created, removing it" | indent 2
    sudo docker volume rm ${DOCKER_VOLUME_NAME} | indent 2
    if [ $? -eq 0 ]; then
        echo "Docker volume $DOCKER_VOLUME_NAME removed" | indent 2
    else 
        fail "Unable to remove the volume!"
    fi
else
    echo "Docker volume has not been created yet" | indent 2
fi

step "Creating Docker volume $DOCKER_VOLUME_NAME"
sudo docker volume create --name $DOCKER_VOLUME_NAME --opt type=none --opt device=$SUMO_PATH --opt o=bind | indent 2
if [ $? -eq 0 ]; then
    echo "Docker volume $DOCKER_VOLUME_NAME created" | indent 2
else
    fail "Could not create Docker volume $DOCKER_VOLUME_NAME"
fi

# Build the docker image, this step may be replaced by building from dockerhub in the future
step "Checking Docker image $DOCKER_IMAGE_NAME"
sudo docker image inspect $DOCKER_IMAGE_NAME > /dev/null 2>&1
if [ $? -eq 0 ]; then
    echo "Docker image $DOCKER_IMAGE_NAME already built, removing it" | indent 2
    sudo docker image rm $DOCKER_IMAGE_NAME | indent 2
    if [ $? -eq 0 ]; then
        echo "Docker image $DOCKER_IMAGE_NAME removed" | indent 2
    else
        fail "Unable to remove the image!"
    fi
else
    echo "Docker image has not been built yet" | indent 2
fi

step "Pull Docker image $DOCKER_IMAGE_NAME from DockerHub"
sudo docker pull $DOCKER_IMAGE_NAME | indent 2
if [ $? -eq 0 ]; then
    echo "Docker image $DOCKER_IMAGE_NAME pulled" | indent 2
else
    fail "Could not pull Docker image $DOCKER_IMAGE_NAME"
fi

# Build the container from image and expose data from $SUMO_PATH directory to sumo:tag volume
step "Checking folder $SUMO_PATH"
if [ -d "$SUMO_PATH" ]; then
    echo "$SUMO_PATH folder already exists, removing it" | indent 2
    sudo chmod 777 $SUMO_PATH | indent 2
    rm_msg=$(rm -r $SUMO_PATH 2>&1)
    if [ -z "$rm_msg" ]; then
        echo "$SUMO_PATH folder removed" | indent 2
    else
        echo "$rm_msg" | indent 2
        fail "Could not remove $SUMO_PATH folder"
    fi
fi

step "Creating $SUMO_PATH folder"
mkdir --parents $SUMO_PATH | indent 2
echo "$SUMO_PATH folder created" | indent 2

step "Build the container"
sudo docker run --name $DOCKER_CONTAINER_NAME -v $DOCKER_VOLUME_NAME:/home/sumo $DOCKER_IMAGE_NAME | indent 2
if [ $? -eq 0 ]; then
    echo "Docker container $DOCKER_CONTAINER_NAME built" | indent 2
else
    fail "Could not build Docker container $DOCKER_CONTAINER_NAME"
fi

######################## LOCAL SETUP ########################

### Step 3: Local configurations

# Create pathConfig.py
step "Creating pathConfig.py from DEFAULT config"
cp pathConfig_DEFAULT.py pathConfig.py | indent 2

search="SUMO_BINARY = '/home/user/sumo/bin/sumo'"
replace="SUMO_BINARY = '$SUMO_PATH/bin/sumo'"
sed -i "s+${search}+${replace}+g" pathConfig.py
if [ $? -eq 0 ]; then
    echo "SUMO_BINARY has been set" | indent 2
else
    fail "Could not set SUMO_BINARY in pathConfig.py"
fi

search="SUMO_VERSION = ''"
replace="SUMO_VERSION = '$DESIRED_IMAGE_TAG'"
sed -i "s+${search}+${replace}+g" pathConfig.py
if [ $? -eq 0 ]; then
    echo "SUMO_VERSION has been set" | indent 2
else
    fail "Could not set SUMO_VERSION in pathConfig.py"
fi
echo "Config pathConfig.py created" | indent 2

remove_environment_variable()
{
    local variable_to_remove="$1"
    if [ -z $variable_to_remove ]; then
        fail "Environment variable name not defined, can't remove"
    fi

    step "Checking $variable_to_remove environment variable"
    if [ "$(echo ${!variable_to_remove})" ]; then
        echo "Already defined $variable_to_remove has been found: ${!variable_to_remove}, removing it" | indent 2
        
        environment_files=( /etc/environment ~/.bashrc ~/.profile )
        for environment_file in "${environment_files[@]}"; do 
            echo "Checking $environment_file" | indent 2
            if [[ "$(grep $variable_to_remove $environment_file)" ]]; then
                echo "$variable_to_remove definition found in $environment_file, removing it" | indent 4
                sudo sed -i "/^.*$variable_to_remove/d" $environment_file
                if [[ "$(grep $variable_to_remove $environment_file)" ]]; then
                    fail "Could not remove $variable_to_remove definition from $environment_file"
                else
                    echo "$variable_to_remove defintion has been removed from $environment_file" | indent 4
                fi
            else
                echo "File $environment_file does not define $variable_to_remove" | indent 4
            fi
        done
    else
        echo "$variable_to_remove has not been defined yet" | indent 2
    fi
}

check_environment_variable()
{
    local variable_to_check="$1"
    if [ -z $variable_to_check ]; then
        fail "Environment variable name not defined, can't check" 
    fi

    if [[ "$(grep $variable_to_check ~/.profile)" ]]; then
        echo "$variable_to_check defined for the shells in ~/.profile as ${!variable_to_check}"
    else
        fail "Could not define $variable_to_check environment variable for the shells in ~/.profile"
    fi
}

# Check SUMO_HOME and SUMO_BASE environment variable
remove_environment_variable "SUMO_HOME"
remove_environment_variable "SUMO_BASE"

# Add SUMO_HOME and SUMO_BASE to environment variables
step "Adding SUMO_HOME to enviroment variables"
echo "export SUMO_HOME=$SUMO_PATH" >> ~/.profile

check_environment_variable "SUMO_HOME" | indent 2

step "Adding SUMO_BASE to enviroment variables"
echo "export SUMO_BASE=$SUMO_BASE" >> ~/.profile

check_environment_variable "SUMO_BASE" | indent 2

# Refreshing the environment
export SUMO_HOME=$SUMO_PATH
export SUMO_BASE=$SUMO_BASE

echo -e "${GREEN}SUMO version $DESIRED_IMAGE_TAG installed correctly!"

exit 0