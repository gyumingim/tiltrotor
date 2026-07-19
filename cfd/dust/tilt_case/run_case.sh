#!/usr/bin/env bash
# Run one tilt case (dust_pre -> dust -> dust_post) inside the dust:0.8.2b image.
#
# Usage (from a host shell that can reach Docker):
#   MSYS_NO_PATHCONV=1 docker run --rm \
#     -v "//c/Users/a3162/Documents/GitHub/tiltrotor/cfd/dust/tilt_case":/work \
#     -w /work/<case_dir> dust:0.8.2b bash /work/run_case.sh
#
# For a long solve, run it DETACHED so it survives the shell:
#   MSYS_NO_PATHCONV=1 docker run -d --name dust_<case> \
#     -v "//c/.../cfd/dust/tilt_case":/work -w /work/<case_dir> \
#     dust:0.8.2b bash /work/run_case.sh
#   docker logs -f dust_<case>
#
# The three cases here each finish in ~5-15 s (coarse mesh, ~80 steps), so the
# detached form is optional; it is the recommended pattern for heavier sweeps.
set -e
echo "=== $(pwd) ==="
cp -f /work/naca0012.c81 ./naca0012.c81 2>/dev/null || true
echo "--- dust_pre ---";  dust_pre  dust_pre.in  > pre.log   2>&1; tail -3 pre.log
echo "--- dust (solve) ---"; dust    dust.in      > solve.log 2>&1; tail -3 solve.log
echo "--- dust_post ---"; dust_post dust_post.in > post.log  2>&1; tail -3 post.log
echo "=== integral loads ==="
cat Postpro/*loads_wing*.dat
cat Postpro/*loads_rotor*.dat
echo "=== done ==="
