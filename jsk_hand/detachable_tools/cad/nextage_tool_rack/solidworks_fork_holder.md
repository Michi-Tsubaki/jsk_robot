# SolidWorks fork reference

`solidworks_fork_holder.stl` is the saved display tessellation of the
`screwlock_male_longscrew_toolchange_holder-1` occurrence in
`meshes/skrewlock_male_forkasm.SLDASM`. Both occurrences were recovered by
[sldprt-export](https://github.com/XRTC5/sldprt-export/tree/31d3b5a9b115d9cbfc19bbf10906fcc29e8e3c57).
The other occurrence is the long-screw male coupler, shown seated in the source
assembly. `meshes/screwlock_male.SLDASM` contains the separate 37 mm male
coupler and its insert.

The STL is in millimetres relative to the fork seat. From the source
assembly's coordinates in millimetres, its axes are `(-X, -Z, -Y)`,
with the source seat datum at `(-140.94380753, 38.42840138, 1000)`.
The transform turns the support web downward as mounted in the photos. The
existing three approved fork seats supply the WAIST placement. The extrusion
and screw heads are based on the photos.

The long male STL at `meshes/nextage_rack_workcell/long_screwlock_male.stl`
comes from the seated `screwlock_male_longscrew_v4_short_n4-1` occurrence.
Apply the same fork datum as above, then rotate 180° about fork Y so the pins
face the wrist and translate +2.575 mm along fork Z to align the groove with
the tines. Convert that pose into the left tool's existing male-link frame
using the seat transform in `config/left_rack_fork_simulation.yaml`. The
existing gripper spacer meets the male's lower face. In the native wrist
mesh, the eight holes are in the inner ring. Align that ring's entrance
center to fork `(0, 0, 15.125)` mm. The unmodified male's upper outer body
contacts the locking collar's bore before the pins seat. The simulation
uses `long_screwlock_male_ring_fit.stl` with a local radius limit of 17.7 mm
for the upper body. The pins, the fork groove and both native rings retain
their CAD geometry. The contact relief is for verifying pin insertion.
The saved meshes show a four-start male thread and a single-start female
thread. Both have about 2 mm axial pitch between adjacent crests, which
gives different leads (about 8 mm and 2 mm per turn). The demo represents
locking and release kinematically.

To regenerate the simulation male mesh, run
`PYTHONPATH=src python cad/nextage_tool_rack/nextage_male_ring_fit.py /path/to/JSKNextageOpenGripper.urdf`
from the package directory.

The rack scene and EusLisp replay use the derived YUBI mesh
`meshes/nextage_rack_workcell/yubi_body.stl`. It retains the source CAD
triangles except for the original side screwlock shell. The new upper
coupler's 15 mm adapter reaches the recessed mounting surface. Run
`python cad/nextage_tool_rack/nextage_yubi_body.py` to regenerate the mesh.
The needle holder uses the package's left-hand URDF. Its body is turned 90° about
the coupling axis from the side-facing layout, so its flange mounts directly
below the male coupler. The held forceps uses the
3D-COSI mesh from the `agentic_mp` compliant scan's undeformed pose. Its
license and source are recorded in
`meshes/nextage_rack_workcell/forceps-attribution.txt`.

Regenerate the simulation meshes from the package directory with
`python cad/nextage_tool_rack/nextage_as_built_rack_model.py --desk-meshes meshes/nextage_rack_workcell`.
