# Driving roads without a WATO recording

**Design proposal.** The importer and California pilot are unimplemented. WATOSim currently drives [Ring Road and a procedural crossing](../README.md). Its [SUMO worker](integrations.md#reactive-traffic-with-sumo) supports cars on one straight, one-way lane.

Public maps can support a driveable approximation of an unfamiliar road. Without local observations, the simulator cannot establish the exact view from EVE, the position of every curb or the timing of a signal. Use generated scenes for scenario coverage. Reserve claims about real sensor performance for comparisons with independent recordings.

## California pilot

Start eastbound on Folsom Street in San Francisco from 8th to 5th. [SFMTA’s project description](https://www.sfmta.com/projects/folsom-street-implementation) documents changes to the bikeway, transit lanes and boarding islands. Pick one construction date and verify the layout against dated plans. Test a cyclist passing a boarding island and a pedestrian emerging from behind a bus.

Use the [California MUTCD](https://dot.ca.gov/programs/safety-programs/camutcd) for signs and markings. Convert posted mph to m/s at import. At a signalized right turn, test a circular red with a full stop and yielding, a posted prohibition and a red arrow separately. [California DMV guidance](https://www.dmv.ca.gov/portal/handbook/california-driver-handbook/navigating-the-roads/) distinguishes these cases. Verify local restrictions before assigning a case to a particular corner.

## Build one map for every consumer

1. Clip [OpenStreetMap](https://www.openstreetmap.org/copyright) to the route plus surrounding blocks. Add terrain from [USGS 3DEP](https://www.usgs.gov/tools/lidarexplorer) where available. Project everything into local east, north and up coordinates. Record the origin, vertical datum, source dates and licenses.
2. Build one versioned lane graph with stable IDs, boundaries, turn connections, crossings, stop lines and signals. Tag each feature as measured, mapped or inferred. Review missing lane counts, widths and junctions manually. Vary uncertain timings and widths across reproducible runs.
3. Export [Lanelet2](https://github.com/fzi-forschungszentrum-informatik/Lanelet2/blob/master/lanelet2_core/doc/LaneletPrimitives.md) for EVE and [SUMO PlainXML](https://sumo.dlr.de/docs/Networks/PlainXML.html) for traffic from that graph. Extend the worker to handle intersections. Give WATOSim sole control of EVE and use one signal clock. Fail the build if legal turns disagree between exports.
4. Generate roads, curbs, buildings and actors with shared transforms and semantic IDs for collision, LiDAR and camera rendering. Check projected LiDAR edges against camera silhouettes. Add Gaussian appearance only in observed areas.

## Asset shortlist

Keep the [five Chrono vehicles](traffic-assets.md). Upgrade pedestrians and riders first with [MakeHuman’s CC0 system assets](https://www.makehumancommunity.org/assets/assetpacks/makehuman_system_assets.html). Test [Poly Haven asphalt](https://polyhaven.com/a/asphalt_01) for pavement.

For traffic variety, [Car Park and Road Vehicle Fleet](https://3dassets.dev/packs/car-park-and-road-vehicle-fleet) lists 77 CC0 models totaling 74.6 MB. We inspected the [city car](https://3dassets.dev/assets/car-park-and-road-vehicle-fleet-city-car-033e3215) GLB and measured 1,022,376 bytes and 31,000 triangles. It includes steering and wheel animations but no embedded textures. Add a lower-detail mesh for distant traffic.

## Packaging

Check redistribution rights before bundling any download. [CC0](https://creativecommons.org/publicdomain/zero/1.0/) permits copying and adapting assets, including for commercial use. For [CARLA exports](https://carla.readthedocs.io/en/latest/nvidia_simready/), credit [CARLA-specific CC BY assets](https://github.com/carla-simulator/carla#licenses), [link the license and document changes](https://creativecommons.org/licenses/by/4.0/). Check third-party materials separately. Track each asset’s source, hash and redistribution terms. Preserve OpenStreetMap attribution and review [ODbL obligations](https://osmfoundation.org/wiki/Licence_and_Legal_FAQ) before publishing derived databases.
