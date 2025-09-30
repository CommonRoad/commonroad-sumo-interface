# GUI and Headless SUMO Simulation

commonroad_sumo can run the SUMO simulations with  supports different `commonroad_sumo.interface.sumo_simulation_backend.SumoSimulationBackend`. Those backends can be used interchangeably and allow you to seamlessly switch between GUI and Headless simulations.


## Headless SUMO

By utilizing :class:`commonroad_sumo.interface.sumo_simulation_backend.HeadlessSumoSimulationBackend` one can run headless simulations. To maximize performance this uses ``libsumo`` internally.

```python
from commonroad_sumo.interface.sumo_simulation_backend import HeadlessSumoSimulationBackend

sumo_sim_backend = HeadlessSumoSimulationBackend(
    config, wrapper.sumo_cfg_file
)
sumo_sim = SumoSimulation(sumo_sim_backend)
sumo_sim.initialize(config, wrapper)
```

## GUI SUMO


By utilizing :class:`commonroad_sumo.interface.sumo_simulation_backend.GuiSumoSimulationBackend` one can run simulations with the sumo GUI. This uses ``traci`` internally.

```python
from commonroad_sumo.interface.sumo_simulation_backend import GuiSumoSimulationBackend

sumo_sim_backend = GuiSumoSimulationBackend(
    config, wrapper.sumo_cfg_file
)
sumo_sim = SumoSimulation(sumo_sim_backend)
sumo_sim.initialize(config, wrapper)
```
