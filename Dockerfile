
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# xxxxxxxxxxxx Intermediate layer xxxxxxxxxxxxx
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx

FROM ubuntu:18.04 as intermediate
LABEL Description="Intermediate layer of Dockerised Simulation of Urban MObility(SUMO) with Smooth-Lane-Change Option for CommonRoad"

# Turn off interactive install
ENV DEBIAN_FRONTEND=noninteractive

# Enable colored output
ENV TERM xterm-256color

# Update system
RUN apt-get update

# ---------------------------------------------
# ------ Pull and build dependencies  ---------
# ---------------------------------------------

# ------------ SUMO dependencies --------------
RUN apt-get -qq install \
    git \
    python3 \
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
RUN git clone --recursive https://github.com/mo-kli/sumo
WORKDIR /sumo
RUN git checkout smooth_lane_change_merge

# Build SUMO
RUN mkdir /sumo/build/cmake-build
WORKDIR /sumo/build/cmake-build
RUN cmake ../..
RUN make -j $(nproc)
WORKDIR /

# ------- CommonRoad Collision Checker --------

# Install dependencies
## Install libccd
RUN git clone https://github.com/danfis/libccd.git
RUN mkdir /libccd/build
WORKDIR /libccd/build
RUN cmake -G "Unix Makefiles" -DENABLE_DOUBLE_PRECISION=ON -DBUILD_SHARED_LIBS=ON ..
RUN make -j $(nproc)
RUN make install
WORKDIR /

## Install FCL
RUN apt-get -qq install \
    libboost-dev \
    libboost-thread-dev \
    libboost-test-dev \
    libboost-filesystem-dev \
    libeigen3-dev

RUN git clone https://github.com/flexible-collision-library/fcl.git
RUN mkdir /fcl/build
WORKDIR /fcl/build
RUN cmake ..
RUN make -j $(nproc)
RUN make install
WORKDIR /

## Install commonroad_cc
RUN apt-get -qq install \
    python3-dev \
    ssh

ARG SSH_PRIVATE_KEY
RUN mkdir /root/.ssh/
RUN echo "${SSH_PRIVATE_KEY}" > /root/.ssh/id_rsa
RUN chmod 600 /root/.ssh/*

RUN touch /root/.ssh/known_hosts
RUN ssh-keyscan gitlab.lrz.de >> /root/.ssh/known_hosts

RUN git clone git@gitlab.lrz.de:tum-cps/commonroad-collision-checker.git
RUN mkdir /commonroad-collision-checker/build
WORKDIR /commonroad-collision-checker/build
RUN cmake \
    -DADD_PYTHON_BINDINGS=TRUE \
    -DPATH_TO_PYTHON_ENVIRONMENT="/usr" \
    -DPYTHON_VERSION="3.6" \
    -DCMAKE_BUILD_TYPE=Release \
    ..
RUN make -j $(nproc)
WORKDIR /

# ----------- Commonroad-map-tool -------------
RUN git clone git@gitlab.lrz.de:cps/commonroad-map-tool.git
WORKDIR /commonroad-map-tool
# update commit SHA, currently on last state before practical course SS20
RUN git checkout 87245ab878a41b9e3c812cf124bfb11e1e346d12
WORKDIR /

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# xxxxxxxxxxxxxxxx Final layer xxxxxxxxxxxxxxxx
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx

FROM ubuntu:18.04
LABEL Description="Dockerised Simulation of Urban MObility(SUMO) with Smooth-Lane-Change Option for CommonRoad"

# Turn off interactive install
ENV DEBIAN_FRONTEND=noninteractive

# Update system
RUN apt-get update

# ---------------------------------------------
# ----------- Setup dependencies  -------------
# ---------------------------------------------

# ------- CommonRoad Collision Checker --------

# Install dependencies
RUN apt-get -qq install \
    python3 \
    python3-setuptools \
    cmake \
    make \
    g++ \
    libeigen3-dev

## Setup libccd
COPY --from=intermediate /libccd  /libccd
WORKDIR /libccd/build
RUN make install
WORKDIR /
RUN rm -rf /libccd

## Install FCL
COPY --from=intermediate /fcl  /fcl
WORKDIR /fcl/build
RUN make install
WORKDIR /
RUN rm -rf /fcl

## Setup commonroad_cc
COPY --from=intermediate /commonroad-collision-checker /commonroad-collision-checker
WORKDIR /commonroad-collision-checker
RUN python3 setup.py install
WORKDIR /

# ----------- Commonroad-map-tool -------------
# Copy the required sources
COPY --from=intermediate /commonroad-map-tool/crmapconverter     /home/crmapconverter


# ------------ SUMO dependencies --------------
RUN apt-get -qq install \
    python \
    libxerces-c-dev \
    libfox-1.6-0 libfox-1.6-dev \
    libsqlite3-dev \
    libgdal-dev \
    libproj-dev \
    libgl2ps-dev

# Copy the required sources
RUN mkdir -p /home/sumo
COPY --from=intermediate /sumo/bin   /home/sumo/bin
COPY --from=intermediate /sumo/build /home/sumo/build
COPY --from=intermediate /sumo/data  /home/sumo/data
COPY --from=intermediate /sumo/tools /home/sumo/tools

ENV SUMO_HOME=/home/sumo
ENV PATH=$PATH:/home/sumo/bin


# ---------- CommonRoad Interface ------------
# Install CommonRoad Interface dependencies
RUN apt-get -qq install \
    python3-pip \
    python3-dev \
    python3-tk

ADD requirements.txt /temp/
RUN pip3 install --requirement /temp/requirements.txt

ADD sumo2cr                 /home/sumo2cr
ADD sumo_config             /home/sumo_config
ADD sumolib_net             /home/sumolib_net
ADD pathConfig_docker.py    /home/pathConfig.py

# ---------------------------------------------
# ------------ Startup settings  --------------
# ---------------------------------------------
EXPOSE 50051
ENV rpc_server_log_level=info
ENV PYTHONPATH=/home
ENTRYPOINT python3 -u /home/sumo2cr/rpc/sumo_server.py --log_level $rpc_server_log_level

# # Clean the image
RUN apt-get -qq remove --purge \
    cmake \
    make \
    g++
