# Traffic assets

The driving workspace and the optical renderer share five vehicle models. They run locally without a Chrono installation. The `junction` scenario includes a bus and the `fleet` scenario has a mix of vehicles.

## Sources

The meshes and textures in [watosim/assets](../watosim/assets) derive from the following Project Chrono 10.0.0 vehicle data. Keep the bundled [Project Chrono license](../watosim/assets/CHRONO-LICENSE) with any redistribution. The [upstream license](https://github.com/projectchrono/chrono/blob/10.0.0/LICENSE) includes the copyright notice, conditions and disclaimer.

| Model | Source | Near triangles | Far triangles | Switch distance |
| --- | --- | ---: | ---: | ---: |
| Sedan | [sedan](https://github.com/projectchrono/chrono/tree/10.0.0/data/vehicle/sedan) | 51,892 | 8,999 | 45 m |
| SUV | [Nissan_Patrol](https://github.com/projectchrono/chrono/tree/10.0.0/data/vehicle/Nissan_Patrol) | 35,482 | 12,640 | 45 m |
| Bus | [citybus](https://github.com/projectchrono/chrono/tree/10.0.0/data/vehicle/citybus) | 55,598 | 10,163 | 63 m |
| Truck | [truck](https://github.com/projectchrono/chrono/tree/10.0.0/data/vehicle/truck) | 15,948 | 7,003 | 58 m |
| Van | [VW_microbus](https://github.com/projectchrono/chrono/tree/10.0.0/data/vehicle/VW_microbus) | 18,426 | 8,012 | 43 m |

The conversion sets dimensions in metres, assigns body and wheel materials, aligns wheel pivots and creates a lower-detail mesh for each model. The truck is scaled to fit the road. The bus carries a fictional destination display. The compact sedan groups wheel vertices in 2 cm cells and uses half-precision normals. The SUV uses a 2048 × 2048 texture atlas with matching triangle colours for the optical renderer.

[Pedestrians](../watosim/walker_asset.py), [cyclists](../watosim/cycle_asset.py), [signals and stop lines](../watosim/actor_render.py) are generated in the simulator.

## Checking a replacement mesh

Keep model identifiers, size and wheel pivots consistent with the [fleet registry](../watosim/fleet.py). Both levels of detail use the same origin. The browser samples the texture per pixel. The CPU renderer uses a colour per triangle, so the two images can differ slightly.

Run the asset tests from `tools/watosim` to check dimensions, wheel motion, brake lights, texture coordinates and occlusion.

```bash
uv run --locked --python 3.11 --extra drive --extra dev python -m pytest -q tests/test_fleet.py tests/test_traffic_assets.py
```
