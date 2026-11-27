#!/bin/bash
# Rebuild everything in out/ from technic_deck.scad and ref/: STLs, the fit check,
# the drawings, views.png and the 3D viewer. Then: bash tools/serve.sh
set -euo pipefail
export PATH=/opt/homebrew/bin:$PATH
cd "$(dirname "$0")/.."
GEARS=${GEARS:-../../../cad-cam-models}     # League-Robotics/cad-cam-models: lego.scad, four_view.py, viewer3d
mkdir -p out/stl
scad() { openscad --backend=manifold --export-format=binstl -o "out/stl/$1.stl" "${@:2}" technic_deck.scad 2>&1 | grep -E "ERROR|TRACE|assert|WARNING: [^C]" || true; }
scad deck_front -D 'part="assembly"' -D 'show="front"'
scad deck_rear -D 'part="assembly"' -D 'show="rear"'
scad standoffs -D 'part="assembly"' -D 'show="standoffs"'
scad nuts -D 'part="assembly"' -D 'show="nuts"'
scad print_front -D 'part="print_front"'
scad print_rear -D 'part="print_rear"'
[ -f out/stl/ref_chassis.stl ] || uv run -q tools/ref_meshes.py out/stl
uv run -q tools/check.py
uv run -q tools/pics.py
uv run -q "$GEARS/tools/four_view.py" views.png "Romi Technic deck, front half (as mounted, which is also how it prints)" technic_deck.scad -D 'part="front"' \
  --iso-eye=-1,-1.3,-0.9 --iso-title "Iso, from below: standoff pockets, seam pin holes" \
  --note "Outline, mounts and standoff heights: from Pololu's STEP (not a real part). Thickness 7.6 and the 8 mm grid: our picks. Nut and thread sizes: guesses."
cp views.png out/views.png
sed "s|@STL@|$PWD/out/stl|" tools/viewer.json > out/viewer.json
uv run -q --with numpy python "$GEARS/tools/viewer3d/pack.py" out/viewer.json out/viewer.html
cp tools/index.html out/index.html
