# 10. Change the design

All parts are written in Python with [CadQuery](https://github.com/CadQuery/cadquery), so you can change a number and build every file again. To change a single part by hand, open its file from the [step](../step) folder in your CAD program instead.

## Rebuild the parts

```bash
pip install cadquery manifold3d trimesh shapely
python cad/build.py            # writes stl, step and print-list.csv
python cad/assembly.py         # writes step/robot_assembly.step, the complete robot
```

| File | Content |
| --- | --- |
| [cad/params.py](../cad/params.py) | All dimensions |
| [cad/parts_axis.py](../cad/parts_axis.py) | Beams with racks, carriages, arm and gripper |
| [cad/parts_base.py](../cad/parts_base.py) | Base, column rotation, wheels, top bridge and fit tests |
| [cad/gears.py](../cad/gears.py) | Racks and gears |
| [cad/bought.py](../cad/bought.py) | Simple shapes of the bought parts |
| [cad/assembly.py](../cad/assembly.py) | Puts all parts together in any position |
| [cad/build.py](../cad/build.py) | Print directions, walls, infill and weights |

## Check the result

```bash
python cad/printcheck.py       # closed meshes, bed size, areas that start in mid-air
python cad/collide.py          # do parts overlap in the assembled robot?
python calc/crosscheck.py 50   # 50 random arm positions: does anything touch?
python calc/statics.py         # weights, motor torque, tipping
```

`collide.py` lists nine overlaps that are intended: the soft tyres are stretched over their wheels, and the turning discs are drawn into the motors.

## Update the software, the web pages and the downloads

Mast height, travel and reach are also limits in [software/rackbot/config.py](../software/rackbot/config.py). Change them there too, and the same numbers at the top of [web/sim-core.js](../web/sim-core.js).

The two web pages contain their own copy of the 3D model. After a change:

```bash
python cad/export_model.py     # writes web/model.json
python web/build.py            # writes both pages and the ZIP files in docs/downloads
```

---

Previous: [Design basis](09-design-basis.md) | [All chapters](README.md)
