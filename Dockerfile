FROM ubuntu:latest

LABEL Description="Dockerised Simulation of Urban MObility(SUMO) with Smooth-Lane-Change Option for CommonRoad"

# Update system
RUN apt-get update

# Add the SUMO-CommonRoad Interface
ADD scenarios               /home/scenarios
ADD sumo2cr                 /home/sumo2cr
ADD sumo_config             /home/sumo_config
ADD sumolib_net             /home/sumolib_net
ADD pathConfig_docker.py    /home/pathConfig.py

# Install CommonRoad Interface dependencies
RUN apt-get -qq install \
    python3-pip \
    python3-dev \
    python

ADD requirements.txt /temp/
RUN pip3 install --requirement /temp/requirements.txt

# Add startup command for the interface server
EXPOSE 50051
CMD [ "python3", "/home/sumo2cr/interface/sumo_server.py" ]

# Install SUMO dependencies 
RUN apt-get -qq install \
    wget \
    curl\
    g++ \
    make \
    libxerces-c-dev \
    libfox-1.6-0 libfox-1.6-dev \
    git \
    cmake \
    libsqlite3-dev \
    libgdal-dev \
    libproj-dev 

# Checkout SUMO
WORKDIR /temp
RUN git clone https://github.com/octavdragoi/sumo
WORKDIR /temp/sumo
RUN git checkout smooth-lane-change

# Build SUMO
WORKDIR /temp/sumo/build
RUN cmake ..
RUN make -j8

# Copy the binaries and resources
RUN mkdir -p /home/sumo
RUN cp -r /temp/sumo/bin     /home/sumo/bin      \
 && cp -r /temp/sumo/build   /home/sumo/build    \
 && cp -r /temp/sumo/data    /home/sumo/data     \
 && cp -r /temp/sumo/tools   /home/sumo/tools

# Set SUMO_HOME environment variable
ENV SUMO_HOME=/home/sumo  
ENV PYTHONPATH=/home  

# Clean the image
RUN rm -rf /temp
RUN apt-get -qq remove --purge \
    wget \
    curl\
    g++ \
    make \
    git \
    cmake 