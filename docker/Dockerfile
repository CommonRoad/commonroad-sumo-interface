FROM alpine:latest

LABEL Description="Dockerised Simulation of Urban MObility(SUMO) with Smooth-Lane-Change Option"

# Install system dependencies.
RUN apk update && apk upgrade && \
    apk add --no-cache bash git openssh

# Download sumo and switch to correct version
WORKDIR home
RUN git clone https://github.com/octavdragoi/sumo
WORKDIR sumo
RUN git checkout smooth-lane-change
