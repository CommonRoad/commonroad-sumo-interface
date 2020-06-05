
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx 
# xxxxxxxxxxxx Intermediate layer xxxxxxxxxxxxx
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx 

FROM ubuntu:18.04 as intermediate
LABEL Description="Intermediate layer of Dockerised Simulation of Urban MObility(SUMO) with Smooth-Lane-Change Option for CommonRoad"

# Turn off interactive install
ENV DEBIAN_FRONTEND=noninteractive

# Update system
RUN apt-get update

# --------------------------------------------- 
# ------ Pull and build dependencies  ---------
# --------------------------------------------- 

# ----------- Commonroad-map-tool -------------
RUN apt-get -qq install git

ARG SSH_PRIVATE_KEY
RUN mkdir /root/.ssh/
RUN echo "${SSH_PRIVATE_KEY}" > /root/.ssh/id_rsa
RUN chmod 600 /root/.ssh/*

RUN touch /root/.ssh/known_hosts
RUN ssh-keyscan gitlab.lrz.de >> /root/.ssh/known_hosts

RUN git clone git@gitlab.lrz.de:cps/commonroad-map-tool.git
WORKDIR /commonroad-map-tool
RUN git checkout development_SUMO2Commonroad
WORKDIR /

# ------------ SUMO dependencies --------------
RUN apt-get -qq install \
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
RUN git clone --recursive https://github.com/octavdragoi/sumo
WORKDIR /sumo
RUN git checkout smooth-lane-change

# Build SUMO
RUN mkdir /sumo/build/cmake-build
WORKDIR /sumo/build/cmake-build
RUN cmake ../..
RUN make -j $(nproc)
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
    python \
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
# WORKDIR /
# RUN rm -rf /temp
# RUN apt-get -qq remove --purge \
#     wget \
#     curl\
#     g++ \
#     make \
#     git \
#     cmake 