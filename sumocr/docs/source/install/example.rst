.. _example-index:

========================================
Minimal examples for using the interface
========================================

The following code snippets demonstrate how to use the Sumo interface using minimal example. To run a motion planner on
*interactive scenarios* from the CommonRoad database, please start with the scripts provided in
`this repository <https://gitlab.lrz.de/tum-cps/commonroad-interactive-scenarios>`_.
There are two options for using the Sumo interface:

  - :ref:`howto_local_sumo`.
  - :ref:`howto_docker_sumo`.

Simulation Configuration
=========================

Further options for the interface can be found in the sumo-interface config file `sumocr/sumo_config/default.py`.
When creating your own configuration files for simulations, they need to be derived from this class.

.. _howto_local_sumo:

Option 1: Interface with local installation of SUMO
====================================================

This option requires the additional installation of SUMO as described in :ref:`installation`.

The following example shows how the interface can be integrated into an existing trajectory planner.
Plug in a trajectory planner and run:

.. code-block:: python

  from sumo2cr.interface.sumo_simulation import SumoSimulation
  from sumo2cr.visualization.video import create_video
  from scenarios.a9.scenario_config import Conf as conf

  sumo_sim = SumoSimulation()
  sumo_sim.initialize(conf)

  output_folder = "/path/to/output_folder"

  for t in range(conf.simulation_steps):
    ego_vehicles = sumo_sim.ego_vehicles
    commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step)

     # plan trajectories for all ego vehicles
    for id, ego_vehicle in ego_vehicles.items():
        current_state = ego_vehicle.current_state
        ego_trajectory =  # plug in trajectory planner here
        ego_vehicle.set_planned_trajectory(ego_trajectory)

    sumo_sim.simulate_step()

  sumo_sim.stop()
  # obtain the complete scenario
  scenario = sumo_sim.commonroad_scenarios_all_time_steps()
  # create a video
  create_video(sumo_sim, conf.video_start, conf.video_end, output_folder)

.. _howto_docker_sumo:

Option 2: Interface with dockerized installation of SUMO
========================================================

The SUMO simulator runs inside a docker container and is interfaced through a gRPC interface.
The docker image and gRPC communication is completely managed by this package.

Usage
-----

Create a **SumoInterface** that manages the docker image instance and start the simulator

.. code-block:: python

  # Create Interface to dockerized SUMO simulator
  sumo_interface = SumoInterface()
  sumo_client: SumoClient = sumo_interface.start_simulator()


The `sumo_client` maps all methods and attributes of the :py:class:`interface.sumo_simulation.SumoSimulation`
used in Option 1 and provides the interface to the simulator in the docker container.
Thus, the simulation can be executed similarly like in Option 1.

.. code-block:: python

  # Run the simulation
  sumo_client.initialize(conf)

  for t in range(conf.simulation_steps):
      ego_vehicles = sumo_client.ego_vehicles
      time_step = sumo_client.current_time_step
      commonroad_scenario: Scenario = sumo_client.commonroad_scenario_at_time_step(time_step)

      # plan trajectories for all ego vehicles
      for id, ego_vehicle in ego_vehicles.items():
          current_state = ego_vehicle.current_state
          state = deepcopy(current_state)
          state.time_step = 1
          ego_trajectory = [state]
          ego_vehicle.set_planned_trajectory(ego_trajectory)

      sumo_client.simulate_step()

  sumo_client.stop()

Remember to stop the simulator after the simulation is finished:

.. code-block:: python

  sumo_interface.stop_simulator()
