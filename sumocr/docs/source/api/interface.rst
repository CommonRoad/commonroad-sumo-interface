Interface
==========

This module includes the interface for sumo simulation and ego vehicle.


.. automodule:: interface.sumo_simulation

Sumo Simulation
----------------


``SumoSimulation`` class
^^^^^^^^^^^^^^^^^^^^^^^^^
.. autoclass:: SumoSimulation
   :members:
   :member-order: bysource


.. automodule:: interface.ego_vehicle

Ego Vehicle
----------------


``EgoVehicle`` class
^^^^^^^^^^^^^^^^^^^^^^^^
.. autoclass:: EgoVehicle
   :members:
   :member-order: bysource


Helper Functions
------------------

.. automodule:: interface.util

.. autofunction:: get_route_files
.. autofunction:: initialize_id_dicts
.. autofunction:: generate_cr_id
.. autofunction:: cr2sumo
.. autofunction:: sumo2cr


``NetError`` class
^^^^^^^^^^^^^^^^^^^^^^^^
.. autoclass:: NetError
   :members:
   :member-order: bysource


``RouteError`` class
^^^^^^^^^^^^^^^^^^^^^^^^
.. autoclass:: RouteError
   :members:
   :member-order: bysource


``OutOfLanelet`` class
^^^^^^^^^^^^^^^^^^^^^^^^
.. autoclass:: OutOfLanelet
   :members:
   :member-order: bysource
