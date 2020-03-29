#!/bin/bash
cat << EOF
Script to test the functionality of the maps generated for the interactive SUMO-CommonRoad interface

Step 1: Setup the environment
    
    Add the source root to PYTHON_PATH and prepare the log folder

Step 2: Testing

    Run the test program on all scenarios in the scenario_folder
    
EOF

######################## ENV SETUP ########################

### Step 1: Setup the environment

# Check for the source directory
pushd "$PWD/../../.."
source_root=$PWD
popd
echo "Check source root"
if [[ $PYTHONPATH == *"$source_root"* ]]; then
    echo "Source root already defined"
else
    echo "Defining source root"
    if [ -z "$PYTHONPATH" ]; then
        export PYTHONPATH=$source_root
    else
        export PYTHONPATH=$PYTHONPATH:$source_root
    fi

    if [[ $PYTHONPATH == *"$source_root"* ]]; then
        echo "Source root defined as $PYTHONPATH"
    else
        echo "Cannot define source root"
        exit 1
    fi
fi


# Prepare log folder
log_folder="$PWD/logs"
echo "Check log folder $log_folder"
if [[ -d "$log_folder" ]]; then
    echo "Log folder found, erasing"
    rm $log_folder/*
else
    echo "Creating log folder $log_folder"
    mkdir $log_folder
fi

######################## TESTING ########################

### Step 2: Testing

# Process the scenarios
RED="\033[1;31m"
GREEN="\033[1;32m"
NOCOLOR="\033[0m"

pushd "$PWD/../../../scenarios"
scenario_folder=$PWD
popd

. ~/.profile # Load the environment
echo "Check scenario_folder folder $scenario_folder"
if [[ -d "$scenario_folder" ]]; then

    echo "Testing scenarios in folder $scenario_folder"
    for d in $scenario_folder/*/ ; do
        scenario=$(basename $d)

        echo "Processing $scenario"
        python3 test_map_sumo_sim.py $scenario &> "$log_folder/$scenario.log"
        if [ $? -eq 0 ]; then
            echo -e "${GREEN}PASSED${NOCOLOR}"
        else
            echo -e "${RED}FAILED${NOCOLOR}"
        fi
    done
else
    echo "The given folder does not exist: $scenario_folder"
    exit 1
fi

