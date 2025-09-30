The conversion of CommonRoad scenarios to SUMO is split into to main parts:
* Map conversion
* Traffic conversion or generation
Specifically, the map conversion takes a CommonRoad LaneletNetwork and converts it into a SUMO network. After a LaneletNetwork has been converted, either existing traffic from the Scenario can be converted to SUMO or random traffic can be generated on the network.

## Map Conversion

Ideas:
* Provide a way to select different heuristics
* Advanced configuration e.g. generate crossings

### Step 1. Edge and Lane Partitioning

In contrast to a CommonRoad network, a SUMO network consists of Edges and Nodes, and each edge can have multiple lanes.

### Step 2. Intersection Processing


### Step 3. Forking Point Processing
