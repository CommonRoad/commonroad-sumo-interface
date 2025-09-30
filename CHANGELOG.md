# 2025.1.3 [wip]

- feat(cr2sumo): more robust map matching for trajectory traffic generation
- feat(simulation/interactive): add initial calibration of dynamic obstacles in simulation
- feat(simulation/interactive): add method to retrieve solution from interactive simulation result
- fix(simulation/interactive): interactive simulation might stop early if planner reaches goal in future
- fix(cr2sumo): use lane end in case of uncertain arrival position
- fix(helpers): errors from SUMO tool and application invocations aren't always correctly communicated
- docs(cr2sumo): more descriptive documentation for SumoMapMatcher
- chore(simulation): consistent scenario creation
- chore(scenario): remove deprecated `ScenarioWrapper`
- chore(sumo_config): remove `SumoConfig` and use specialized config objects instead
- chore(visualization): cleanup video creation functionality

# 2025.1.2

- feat(cr2sumo): add route extension to trajectory traffic generation
- feat(simulation/interactive): support interactive open-loop simulations
- fix(simulation/interactve): solution trajectory does not include initial state
- chore: upgrade SUMO to 1.24.0

# 2025.1.1

- feat: update minimum python version to python 3.10
- feat(simulation/interactive): wrap motion planner errors for better error handling
- fix(simulation/interactive): interactive simulation requires planned states to have slip_angle
- chore: make project PEP621 compatible

# 2025.1

- Add pre-commit hooks for:
  - flake8
  - isort
  - black
  - mympy (only on parts of the codebase)
- Add test coverage report to pipeline
- Logging is no longer configured inside this library, instead this is left to the consumer
- Improve documentation
  - Reorganize into more descriptive sections
  - Add API auto documentation to generate API documentation automatically from the source code
  - Update and add examples
- Major refactoring of the interface to
  - enable sumo-gui support
  - allow full bi-directional sync between CommonRoad and SUMO for vehicles, pedestrians, and traffic lights
- Migrate the map conversion logic `cr2sumo` from `commonroad-scenario-designer` to this interface
- Add new traffic generation modes: resimulation, delay, demand, infrastructure and random


# 2024.1

- Compatability with commonroad-io 2024.x

# 2023.4

- Support for Python 3.8 enabled

# 2023.3

- Refactoring

# 2022.3

- bugfix for duplicate edge ids (see issue #14)

# 2022.2

- ensure compatability with commonroad-io 2022.3

# 2022.1

- changed license to BSD 3-Clause (see LICENSE.txt)
- update requirements

# 2021.5

- improved speed of the SUMO co-simulation
- removed map conversion function that are now available in the commonroad scenario designer
