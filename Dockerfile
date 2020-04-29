FROM ubuntu:18.04

LABEL Description="Dockerised Simulation of Urban MObility(SUMO) with Smooth-Lane-Change Option for CommonRoad"

# Turn off interactive install
ENV DEBIAN_FRONTEND=noninteractive

# Update system
RUN apt-get update

# --------------------------------------------- 
# ---- Add the SUMO-CommonRoad Interface ------
# --------------------------------------------- 
ADD scenarios               /home/scenarios
ADD sumo2cr                 /home/sumo2cr
ADD sumo_config             /home/sumo_config
ADD sumolib_net             /home/sumolib_net
ADD pathConfig_docker.py    /home/pathConfig.py

# Install CommonRoad Interface dependencies
RUN apt-get -qq install \
    python3-pip \
    python3-dev \
    python3

ADD requirements.txt /temp/
RUN pip3 install --requirement /temp/requirements.txt

# Add startup command for the interface server
EXPOSE 50051
CMD [ "python3", "-u" ,"/home/sumo2cr/interface/sumo_server.py" ]

# --------------------------------------------- 
# ------ Checkout commonroad-map-tool ---------
# --------------------------------------------- 
ADD crmapconverter             /home/crmapconverter
RUN apt-get -qq install git
# 
# WORKDIR /temp
# RUN git clone https://gitlab.lrz.de/cps/commonroad-map-tool.git
# WORKDIR /temp/commonroad-map-tool
# RUN git checkout develop
# 
# # Copy the required sources
# RUN cp -r /temp/commonroad-map-tool/crmapconverter     /home/crmapconverter

# --------------------------------------------- 
# -------- Install SUMO dependencies ----------
# --------------------------------------------- 
RUN apt-get -qq install \
    wget \
    curl\
    g++ \
    make \
    libxerces-c-dev \
    libfox-1.6-0 libfox-1.6-dev \
    cmake \
    libsqlite3-dev \
    libgdal-dev \
    libproj-dev \
    libgl2ps-dev 

# Checkout SUMO
WORKDIR /temp
RUN git clone --recursive https://github.com/octavdragoi/sumo
WORKDIR /temp/sumo
RUN git checkout smooth-lane-change

# Build SUMO
RUN mkdir /temp/sumo/build/cmake-build
WORKDIR /temp/sumo/build/cmake-build
RUN cmake ../..
RUN make -j $(nproc)

# Copy the binaries and resources
RUN mkdir -p /home/sumo
RUN cp -r /temp/sumo/bin     /home/sumo/bin      \
 && cp -r /temp/sumo/build   /home/sumo/build    \
 && cp -r /temp/sumo/data    /home/sumo/data     \
 && cp -r /temp/sumo/tools   /home/sumo/tools

# Set SUMO_HOME environment variable 
ENV PYTHONPATH=/home  
ENV SUMO_HOME=/home/sumo

# Clean the image
RUN rm -rf /temp
RUN apt-get -qq remove --purge \
    wget \
    curl\
    g++ \
    make \
    git \
    cmake 