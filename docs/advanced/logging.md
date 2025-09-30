# Logging

commonroad_sumo by default defines the ``commonroad_sumo`` handler and attaches a ``NullHandler`` to it. To configure logging you have two options:

- Configure the global/application logger, which the ``commonroad_sumo`` logger will fall back to

```python
import logging
logger = logging.getLogger()
logger.setLevel(logging.DEBUG)
logger.addHandler(logging.StreamHandler())
```

- Configure only the ``commonroad_sumo`` logger


```python
import logging
commonroad_sumo_logger = logging.getLogger("commonroad_sumo")
commonroad_sumo_logger.setLevel(logging.DEBUG)
commonroad_sumo_logger.addHandler(logging.StreamHandler())
```


The first option will set the log level for your whole application to ``DEBUG``, whereas the second option lets you control the log level for only `commonroad_sumo`.
