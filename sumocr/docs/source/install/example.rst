.. _example-index:

========================================
Examples for using the interface
========================================

Run interactive CommonRoad scenarios
========================================

To run a motion planner on interactive
scenarios from the CommonRoad database, denoted by the suffix :code:`I`,
please use the scripts provided in the `commonroad-interactive-scenarios
repository <https://gitlab.lrz.de/tum-cps/commonroad-interactive-scenarios>`_ and have a look at the tutorials
`tutorials <https://commonroad.in.tum.de/sumo-interface>`_.


Run with custom scenarios
==========================

Further options for the interface can be found in the sumo-interface config file `sumocr/sumo_config/default.py`.
When creating configuration files for simulations, they need to be derived from this class.
However, creating your own scenarios for simulation is currently not recommended.
In the future, we will provide additional tools for the convenient creation of scenarios.

.. _howto_local_sumo:

Run Simulation
--------------

This option requires the additional installation of SUMO as described in :ref:`installation`.

The following example shows how the interface can be integrated into an existing trajectory planner.
Make sure the folder `example_scenarios`, which can be found in the repository, was added to the python path.
Plug in a trajectory planner and run:

.. code-block:: python

  from sumo2cr.interface.sumo_simulation import SumoSimulation
  from sumo2cr.visualization.video import create_video
  from example_scenarios.a9.scenario_config import Conf as conf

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

