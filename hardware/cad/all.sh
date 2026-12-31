#!/usr/bin/env bash
# full chain: CAD -> checks -> URDF/MJCF -> kinematic + physics checks -> renders
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p build
AI=${FREECAD:?set FREECAD to the FreeCAD 1.1 AppImage}
PY=${PY:-python3}                       # needs mujoco, trimesh, scipy
FC() { timeout 2400 "$AI" freecadcmd -c "exec(open('$1').read())" 2>&1 | grep -vE "^\(C\)|FreeCAD is free|Step File|Statistics|Transfer|WorkSession|^\*+|^\s*$|saving|%\)" ; }
echo "== cad_build"; FC hardware/cad/cad_build.py > build/cad_build.log; grep -E "dropped|wing|SANITY|valid False|TOTAL" build/cad_build.log
echo "== cad_check"; FC hardware/cad/cad_check.py | tee build/cad_check.log | grep -vE "^\s+min clearance" ; grep -E "min clearance" build/cad_check.log | head -6
echo "== describe"; $PY hardware/cad/describe.py | tee build/describe.log | sed -n '1p;$p'
echo "== urdf"
(
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/humble/setup.bash && check_urdf resources/urdf/chick.urdf | head -2
)
echo "== mj_check"; $PY hardware/cad/mj_check.py
echo "== sim"; SIMRC=0; $PY hardware/cad/sim.py > build/sim_summary.txt || SIMRC=$?; grep -vE "^(K|poles|pend) " build/sim_summary.txt
[ "$SIMRC" = 0 ] || { echo "SIM GATE FAILED (exit $SIMRC)"; exit 1; }
echo "== render"; MUJOCO_GL=egl $PY hardware/cad/render.py 2>/dev/null | grep -E "still stand_side|frames|video"
echo "== fastener_check"; FC hardware/cad/fastener_check.py > build/fastener_check.log; grep -E "^BAD|CHECK" build/fastener_check.log
echo "== path_sweep"; $PY hardware/cad/path_sweep.py | tee build/path_sweep.log | grep -vE "^\s+hits" | tail -14
echo "== print_check"; $PY hardware/cad/print_check.py > build/print_check.log; grep -E "^(OK|BAD)|PRINT CHECK" build/print_check.log | cut -c1-150
echo "== coupons + print package"; FC hardware/cad/coupon.py > build/coupon.log; $PY hardware/cad/package.py
echo "== exploded view"; $PY hardware/cad/explode_html.py
echo "== export"                                # the generated files this repository keeps
mkdir -p hardware/reference/step hardware/reference/assembly
# Stable exchange headers so identical part geometry yields identical files.
for f in build/step/*.step build/cad/chick_assembly.step; do
  t=hardware/reference/step/$(basename "$f")
  sed -E "/^FILE_NAME/s/[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}/1970-01-01T00:00:00/" "$f" > "$t"
done
cp build/manifest.json hardware/reference/manifest.json
cp build/mass_props.json resources/mass_props.json
$PY training/drop_props.py
$PY hardware/shell-front-rear/visuals.py
cp build/chick_explode.html hardware/reference/assembly/screen_explode.html
