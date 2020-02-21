FROM alpine:latest

LABEL Description="Dockerised Simulation of Urban MObility(SUMO) with Smooth-Lane-Change Option"

# Install system dependencies.
#RUN apt-get update && apt-get -qq install \
#    wget \
#    curl\
#    g++ \
 #   make \
#   libxerces-c-dev \
 #   libfox-1.6-0 libfox-1.6-dev \
#    python \
#    git \
#    cmake \
#    libsqlite3-dev

RUN apk update && apk upgrade && \
    apk add --no-cache bash git openssh

# Download and extract source code
WORKDIR home
RUN git clone https://github.com/octavdragoi/sumo
WORKDIR sumo
RUN git checkout smooth-lane-change
# RUN mkdir -p build
# WORKDIR build
# RUN cmake ..
# Run make -j8

# Configure
# RUN adduser $SUMO_USER --disabled-password
