.. _install-index:

==============================
Installation
==============================

This interface couples the framework for motion planning of automated vehicles based on CommonRoad_io_ and the traffic simulator SUMO_.

.. _CommonRoad_io: https://pypi.org/project/commonroad-io

.. _SUMO: https://sumo.dlr.de

Prerequisites
==============

The package is written in Python 3.6 and tested on Linux.
Install required packages:

.. code-block:: console

  cd sumo-interface
  pip install -r requirements.txt
  sudo apt-get install ffmpeg

And add the absolute path of `commonroad-sumo-interface` to your Python interpreter.


Install SUMO
==============

Clone a customized version of SUMO for smooth lane changes from https://github.com/octavdragoi/sumo and check out branch `smooth-lane-change`.
For installation we recommend building with:

.. code-block:: console

  sudo apt-get install cmake python g++ libxerces-c-dev libfox-1.6-dev libgdal-dev libproj-dev libgl2ps-dev swig
  cd sumo
  export SUMO_HOME="$PWD/sumo"
  mkdir build && cd build
  cmake ..
  make -j8

More options on the installation can be found here: https://sumo.dlr.de/wiki/Installing/Linux_Build .

Configure SUMO and local environment
========================================

Copy the file `pathConfig_DEFAULT.py` and rename it to `pathConfig.py`. Add local paths, if required.
