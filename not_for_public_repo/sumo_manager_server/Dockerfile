# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# xxxxxxxxxxxxxxx Global scope xxxxxxxxxxxxxxxx
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx

# Define Python version
ARG PYTHON_ENVIRONMENT="/usr"
ARG PYTHON_VERSION=3.7

# PythonPath file
ARG COMMONROAD_PTH="/usr/lib/python${PYTHON_VERSION}/site-packages/commonroad.pth"

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# xxxxxxxxxxxx Intermediate layer xxxxxxxxxxxxx
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx

FROM python:3.7-slim as intermediate
LABEL Description="Intermediate layer of Dockerised Simulation of Urban MObility(SUMO) with Smooth-Lane-Change Option for CommonRoad"

# Turn off interactive install
ENV DEBIAN_FRONTEND=noninteractive

# Enable colored output
ENV TERM xterm-256color

# Update system
RUN apt-get update

# Define Python version
ARG PYTHON_ENVIRONMENT
ARG PYTHON_VERSION
ENV PYTHON_ENVIRONMENT=$PYTHON_ENVIRONMENT
ENV PYTHON_VERSION=$PYTHON_VERSION

# PythonPath file
ARG COMMONROAD_PTH
ENV COMMONROAD_PTH=$COMMONROAD_PTH

# Add SSH private key to allow download from private repos
RUN apt-get -qq install ssh
ARG SSH_PRIVATE_KEY
RUN mkdir /root/.ssh/
RUN echo "${SSH_PRIVATE_KEY}" > /root/.ssh/id_rsa
RUN chmod 600 /root/.ssh/*

RUN touch /root/.ssh/known_hosts
RUN ssh-keyscan gitlab.lrz.de >> /root/.ssh/known_hosts

# ---------------------------------------------
# ------ Pull and build dependencies  ---------
# ---------------------------------------------

# ------------ SUMO dependencies --------------

RUN apt-get -qq install \
    git \
#    python${PYTHON_VERSION} \
    wget \
    curl\
    g++ \
    cmake \
    make \
    libxerces-c-dev \
    libfox-1.6-0 libfox-1.6-dev \
    libsqlite3-dev \
    libgdal-dev \
    libproj-dev \
    libgl2ps-dev

# Checkout SUMO
RUN git clone --recursive https://github.com/mo-kli/sumo
WORKDIR /sumo
RUN git fetch
RUN git checkout smooth_lane_change_merge

# Build SUMO
RUN mkdir /sumo/build/cmake-build
WORKDIR /sumo/build/cmake-build
RUN cmake ../..
RUN make -j $(nproc)
WORKDIR /

# ------- CommonRoad-IO --------

RUN git clone git@gitlab.lrz.de:cps/commonroad-io.git
WORKDIR commonroad-io
RUN git fetch
RUN git checkout develop
WORKDIR /

# ------- CommonRoad Drivability Checker --------

RUN git clone git@gitlab.lrz.de:tum-cps/commonroad-drivability-checker.git
WORKDIR commonroad-drivability-checker
RUN git fetch
RUN git checkout 28686ef451daa91f801f8e6e74959ac21deeced2
WORKDIR /

# -- CommonRoad Curvilinear Coordinate System --

RUN git clone git@gitlab.lrz.de:cps/commonroad-curvilinear-coordinate-system.git
WORKDIR commonroad-curvilinear-coordinate-system
RUN git fetch
RUN git checkout 0f21a760e8afa76fa62332c8556902d9122fc4f4
WORKDIR /

# ----------- Commonroad-map-tool -------------
RUN pip install git+https://github.com/SciTools/cartopy.git --no-binary cartopy
RUN git clone git@gitlab.lrz.de:cps/commonroad-map-tool.git
WORKDIR commonroad-map-tool
RUN git fetch
RUN git checkout develop
WORKDIR /

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
# xxxxxxxxxxxxxxxx Final layer xxxxxxxxxxxxxxxx
# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx

FROM ubuntu:18.04
LABEL Description="Dockerised Simulation of Urban MObility(SUMO) with Smooth-Lane-Change Option for CommonRoad"

# Define Python version
ARG PYTHON_ENVIRONMENT
ARG PYTHON_VERSION
ENV PYTHON_ENVIRONMENT=$PYTHON_ENVIRONMENT
ENV PYTHON_VERSION=$PYTHON_VERSION

# PythonPath file
ARG COMMONROAD_PTH
ENV COMMONROAD_PTH=$COMMONROAD_PTH

# Turn off interactive install
ENV DEBIAN_FRONTEND=noninteractive

# Update system
RUN apt-get update

# ---------------------------------------------
# ----------- Setup dependencies  -------------
# ---------------------------------------------

# Install dependencies
RUN apt-get -qq install \
    cmake \
    make\
    g++ \
    git \
    libeigen3-dev \
    python3-pip

RUN apt-get -qq install \
    python${PYTHON_VERSION} \
    python${PYTHON_VERSION}-dev \
    python${PYTHON_VERSION}-tk

RUN update-alternatives --install /usr/bin/python python /usr/bin/python${PYTHON_VERSION} 100

RUN python -m pip install pip
RUN python -m pip install --upgrade pip

# ------------ SUMO dependencies --------------

RUN apt-get -qq install \
    libxerces-c-dev \
    libfox-1.6-0 libfox-1.6-dev \
    libsqlite3-dev \
    libgdal-dev \
    libproj-dev \
    libgl2ps-dev

# Copy the required sources
COPY --from=intermediate /sumo/bin   /sumo/bin
#COPY --from=intermediate /sumo/build /sumo/build
COPY --from=intermediate /sumo/data  /sumo/data
COPY --from=intermediate /sumo/tools /sumo/tools

ENV SUMO_HOME=/sumo
ENV PATH=$PATH:/sumo/bin

# ------- CommonRoad-IO --------

COPY --from=intermediate /commonroad-io  /tmp/commonroad-io
WORKDIR /tmp/commonroad-io
RUN python -m pip install .
WORKDIR /

# ------- CommonRoad Drivability Checker --------

COPY --from=intermediate /commonroad-drivability-checker  /tmp/commonroad-drivability-checker
WORKDIR /tmp/commonroad-drivability-checker
RUN bash build.sh -e $PYTHON_ENVIRONMENT -v $PYTHON_VERSION --cgal --serializer -i -j $(nproc) --no-root
# WORKAROUND The place of the pycrcc library has been changed with the new crcc version, but thic change is not followed by pycrccosy
RUN cp ./commonroad_dc/pycrcc.cpython-$(echo "$PYTHON_VERSION" | sed 's/\.//g')m-x86_64-linux-gnu.so ./pycrcc.cpython-$(echo "$PYTHON_VERSION" | sed 's/\.//g')m-x86_64-linux-gnu.so
RUN cp ./commonroad_dc/libcrcc.a ./libcrcc.a
RUN python -m pip install .
WORKDIR /

# -- CommonRoad Curvilinear Coordinate System --

COPY --from=intermediate /commonroad-curvilinear-coordinate-system  /tmp/commonroad-curvilinear-coordinate-system
WORKDIR /tmp/commonroad-curvilinear-coordinate-system
RUN apt-get -qq install \
    libcgal-dev \
    libgmp-dev \
    libglu1-mesa-dev

RUN python -m pip install pyclipper
RUN mkdir -p build
WORKDIR build
RUN cmake \
    -DPYTHON_INCLUDE_DIR="${PYTHON_ENVIRONMENT}/include/python${PYTHON_VERSION}m" \
    -DPYTHON_LIBRARY="${PYTHON_ENVIRONMENT}/lib/libpython${PYTHON_VERSION}m.so" \
    -DPYTHON_EXECUTABLE="${PYTHON_ENVIRONMENT}/bin/python${PYTHON_VERSION}m" \
    -DADD_TESTS=False \
    -DADD_PYTHON_BINDINGS=True \
    -DCMAKE_BUILD_TYPE=Release \
    ..
RUN make -j $(nproc)
WORKDIR ..
RUN python -m pip install .
WORKDIR /

# ----------- Commonroad-map-tool -------------

COPY --from=intermediate /commonroad-map-tool     /tmp/commonroad-map-tool
WORKDIR /tmp/commonroad-map-tool
RUN python -m pip install .
WORKDIR /

# ---------- CommonRoad Interface ------------

ADD .       /tmp/sumo-interface
WORKDIR /tmp/sumo-interface
RUN python -m pip install .
WORKDIR /

# ------- CommonRoad-IO --------

COPY --from=intermediate /commonroad-io  /tmp/commonroad-io
WORKDIR /tmp/commonroad-io
RUN python -m pip install .
WORKDIR /

ADD ./not_for_public_repo/sumo_manager_server       /sumo_manager_server
WORKDIR /sumo_manager_server
RUN pwd && ls -l && python -m pip install --requirement requirements.txt
WORKDIR /

# ---------------------------------------------
# ------------ Startup settings  --------------
# ---------------------------------------------
EXPOSE 50051
ARG rpc_server_log_level=info
ENV rpc_server_log_level=$rpc_server_log_level
ENV PYTHONPATH=/sumo/tools
ENTRYPOINT python -u /sumo_manager_server/sumo_server.py --log_level ${rpc_server_log_level}

# # Clean the image
RUN apt-get -qq remove --purge \
    cmake \
    make\
    g++ \
    git

RUN rm -r /tmp/*
