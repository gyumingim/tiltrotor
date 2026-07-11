# Local 3-D RANS — OpenFOAM in Docker

Full 3-D viscous CFD of the aircraft, run locally (no cloud, no GPU) via the
official OpenFOAM Docker image. This is what beat the "local 3-D is impossible"
wall (gmsh can't add 3-D prism layers).

## Prereqs
- Docker Desktop running (WSL2 backend). Pull once:
  `docker pull opencfd/openfoam-default:latest`  (OpenFOAM v2512, ~2.2 GB)
- The wing-body-tail STL: `python cfd/build_cfd_geometry.py` writes `oml.stl`.
  Copy it into `aircraft/` (see below); it is in mm and scaled to metres in-case.

## Run (from repo root)
```bash
IMG=opencfd/openfoam-default:latest
docker run --rm -v "$PWD/cfd/openfoam:/work" $IMG bash -c '
  source /usr/lib/openfoam/openfoam2512/etc/bashrc
  export OMPI_ALLOW_RUN_AS_ROOT=1 OMPI_ALLOW_RUN_AS_ROOT_CONFIRM=1   # container is root
  cd /work/aircraft
  surfaceTransformPoints -scale "(0.001 0.001 0.001)" oml.stl constant/triSurface/aircraft.stl
  surfaceFeatureExtract ; blockMesh ; decomposePar -force
  mpirun -np 8 snappyHexMesh -parallel -overwrite
  reconstructParMesh -constant ; rm -rf processor* ; decomposePar -force
  mpirun -np 8 potentialFoam -parallel -writephi
  mpirun -np 8 simpleFoam -parallel
  # drag: postProcessing/forceCoeffs/0/coefficient.dat  (cols: t Cd Cd_p Cd_v Cl ...)
'
```
Angle of attack = rotate the freestream `0/U` and the `liftDir`/`dragDir` in
`system/controlDict` (U = 20*(cos a, 0, sin a)).

## The one hard-won lesson: prism layers
snappyHexMesh's default medial-axis layer settings covered only 1-2 % of this
geometry (sharp wing/fuselage/fairing junctions + thin TE) -> unresolved boundary
layer -> spurious separation -> garbage drag. What fixed it (98 % coverage, y+ ~16):
- `nSurfaceLayers 3` (fewer = easier to insert)
- `relativeSizes false; firstLayerThickness 0.0006` (absolute, sized for y+~30-80)
- `minThickness 0.00005` (keep thin layers instead of deleting them)
- `featureAngle 60` (extrude across more curvature)
- `meshQualityControls` MUST define `errorReduction` + a `relaxed{}` block, or the
  layer step aborts.

## Results / findings
See `cfd/CFD_RESULTS.md` section 5. Headline: at attached flow the 3-D RANS confirms
the low-fi tool's L/D (13.2 vs 13.6), and it reveals the tool's assumed cruise
CL 1.0 is unattainable — the wing separates first.
