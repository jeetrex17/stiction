"""Build every part and save it as a GLB mesh that Gazebo and Genesis can both read.
Run:  /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -P build.py"""
import os
import sys
import bpy

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, here)
import parts
import shapes

shapes.MATERIALS["floor"] = ((.50, .52, .54), 0.0, .30, 1)
# Bare metal needs a room to reflect. The simulators have none, so there it is drawn as light grey paint.
shapes.MATERIALS.update({n: (tuple(max(c, .35) if m > .5 and max(rgb) > .2 else c for c in rgb), min(m, .15), r, a)
                         for n, (rgb, m, r, a) in shapes.MATERIALS.items()})
os.makedirs(f"{here}/meshes", exist_ok=True)
for make in parts.ALL:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = make()
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    lo = [min(v.co[i] for v in obj.data.vertices) for i in range(3)]
    hi = [max(v.co[i] for v in obj.data.vertices) for i in range(3)]
    # export_yup=False keeps z up, as in the simulators
    bpy.ops.export_scene.gltf(filepath=f"{here}/meshes/{obj.name}.glb", use_selection=True, export_yup=False)
    print(f"PART {obj.name:13s} {len(obj.data.polygons):7d} faces  x {lo[0]:.3f}..{hi[0]:.3f}  "
          f"y {lo[1]:.3f}..{hi[1]:.3f}  z {lo[2]:.3f}..{hi[2]:.3f}")
