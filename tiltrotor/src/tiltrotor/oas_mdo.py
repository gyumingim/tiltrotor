"""Coupled aero-structural optimization of the wing via OpenAeroStruct (OpenMDAO).

optimize.py runs a single-fidelity DE over the whole aircraft; the wing's aero and
structure are evaluated separately and never coupled. This does a real MONOLITHIC
aero-structural optimization: OpenAeroStruct couples a VLM (aero) to a spatial-beam
FEM (a tubular carbon spar — our actual spar) so the wing DEFORMS under load and the
deformed shape feeds back into the aero, then OpenMDAO's gradient optimizer (SLSQP,
analytic/complex-step derivatives) sizes the twist distribution + spar wall thickness
to MINIMISE cruise drag subject to L = W and a KS aggregated stress (failure) limit.

That is the MDO fidelity step the roadmap calls for: the coupled adjoint-style
optimum our decoupled DE can only approximate. Electric craft → no fuel burn, so the
objective is CD (min-drag design) rather than Breguet fuel burn.

Honest scope: low-fidelity within its class (VLM + beam, same physics family as our
tool, not RANS + shell FEM) — the value is the COUPLING and the gradient optimum, not
a fidelity jump in either discipline alone. Pure Python (openmdao + openaerostruct).
"""
from __future__ import annotations

import numpy as np

# carbon-tube spar (our real spar material), representative pultruded CFRP
CFRP_E = 70e9         # [Pa] Young's modulus (axial)
CFRP_G = 5e9          # [Pa] shear modulus (matrix-dominated)
CFRP_YIELD = 600e6    # [Pa] strength
CFRP_RHO = 1600.0     # [kg/m^3]


def _wing_mesh(dv, n_y=11, n_x=2):
    """A VLM mesh for our planform: span, taper, sweep baked into a rect mesh.
    generate_mesh('rect') returns a bare (num_x, num_y, 3) array (root at y=0)."""
    from openaerostruct.meshing.mesh_generator import generate_mesh
    root_chord = 2 * dv.wing_area_m2 / (dv.span_m * (1 + dv.taper))
    mesh = generate_mesh({"num_y": n_y, "num_x": n_x, "wing_type": "rect",
                          "symmetry": True, "span": dv.span_m,
                          "root_chord": float(root_chord)})
    ny = mesh.shape[1]
    y = mesh[0, :, 1]
    semi = float(np.abs(y).max())                  # root at y=0, tip at |y|=semi
    tan_sweep = np.tan(np.radians(dv.sweep_deg))
    for j in range(ny):
        eta = abs(y[j]) / semi                      # 0 root -> 1 tip
        scale = 1.0 - (1.0 - dv.taper) * eta        # linear-taper chord scale
        c_le, c_te = mesh[0, j, 0], mesh[-1, j, 0]
        qc = c_le + 0.25 * (c_te - c_le)            # quarter-chord anchor
        mesh[:, j, 0] = qc + (mesh[:, j, 0] - qc) * scale + tan_sweep * abs(y[j])
    return mesh


def aerostructural_optimize(dv, inp, res, n_y=11) -> dict:
    import openmdao.api as om
    from openaerostruct.integration.aerostruct_groups import AerostructGeometry, AerostructPoint

    mesh = _wing_mesh(dv, n_y=n_y)
    toc = 0.13
    surface = {
        "name": "wing", "symmetry": True, "S_ref_type": "wetted", "mesh": mesh,
        "fem_model_type": "tube",
        "thickness_cp": np.array([0.0008, 0.0012, 0.0018]),   # spar wall [m], DV
        "twist_cp": np.array([2.0, 1.0, 0.0]),                # [deg], DV
        "t_over_c_cp": np.array([toc]), "original_wingbox_airfoil_t_over_c": toc,
        "CL0": 0.0, "CD0": 0.010,          # parasite delta (fuselage/booms), from our build-up
        "with_viscous": True, "with_wave": False,
        "k_lam": 0.30, "c_max_t": 0.30,    # 30% laminar run (low-Re airfoil w/ transition)
        "E": CFRP_E, "G": CFRP_G, "yield": CFRP_YIELD, "mrho": CFRP_RHO,
        "fem_origin": 0.35, "wing_weight_ratio": 1.4,
        "struct_weight_relief": True, "distributed_fuel_weight": False,
        "exact_failure_constraint": False,
    }

    from .config import A_SOUND_MS as a
    from . import aero as _aero
    rho = float(_aero._atmosphere(inp.mission.altitude_m).density())
    V = float(inp.mission.cruise_speed_ms)
    # W0 must be "everything EXCEPT the wing structure" — OpenAeroStruct adds its OWN
    # computed spar/wing mass to form the total for the L=W constraint. Subtract the
    # tool's wing structural estimate so the wing mass is not double-counted.
    from . import weights
    try:
        # the tool's REAL estimate -- printed, and per panel. Without the material this
        # fell back to the areal-density figure (959 g against the printed 1124 g), so
        # 165 g of wing was left in W0 and counted twice against the L=W constraint,
        # which is exactly what the comment above says must not happen.
        wing_struct_kg = float(weights.wing_mass_kg(
            dv, inp.material, int(getattr(inp, "n_wings", 1))))
    except Exception:
        wing_struct_kg = 0.0
    W0 = max(float(res.mtow_kg) - wing_struct_kg, 0.5 * float(res.mtow_kg))
    mac = dv.wing_area_m2 / dv.span_m

    prob = om.Problem(reports=False)     # don't litter the project with report dirs
    ivc = om.IndepVarComp()
    ivc.add_output("v", val=V, units="m/s")
    ivc.add_output("alpha", val=4.0, units="deg")
    ivc.add_output("Mach_number", val=V / a)
    ivc.add_output("re", val=rho * V * mac / 1.81e-5, units="1/m")
    ivc.add_output("rho", val=rho, units="kg/m**3")
    ivc.add_output("CT", val=0.0, units="1/s")    # electric: no fuel burn
    ivc.add_output("R", val=1.0e3, units="m")
    ivc.add_output("W0", val=W0, units="kg")
    ivc.add_output("speed_of_sound", val=a, units="m/s")
    ivc.add_output("load_factor", val=1.0)
    ivc.add_output("empty_cg", val=np.zeros(3), units="m")
    prob.model.add_subsystem("prob_vars", ivc, promotes=["*"])

    aerostruct_group = AerostructGeometry(surface=surface)
    prob.model.add_subsystem("wing", aerostruct_group)

    point_name = "AS_point_0"
    AS_point = AerostructPoint(surfaces=[surface])
    prob.model.add_subsystem(point_name, AS_point,
                             promotes_inputs=["v", "alpha", "Mach_number", "re", "rho",
                                              "CT", "R", "W0", "speed_of_sound",
                                              "load_factor", "empty_cg"])
    name = "wing"
    com = point_name + "." + name + "_perf"
    prob.model.connect(name + ".local_stiff_transformed",
                       point_name + ".coupled." + name + ".local_stiff_transformed")
    prob.model.connect(name + ".nodes", point_name + ".coupled." + name + ".nodes")
    prob.model.connect(name + ".mesh", point_name + ".coupled." + name + ".mesh")
    prob.model.connect(name + ".element_mass",
                       point_name + ".coupled." + name + ".element_mass")
    prob.model.connect(name + ".nodes", com + ".nodes")
    prob.model.connect(name + ".cg_location", point_name + ".total_perf." + name + "_cg_location")
    prob.model.connect(name + ".structural_mass",
                       point_name + ".total_perf." + name + "_structural_mass")
    prob.model.connect(name + ".radius", com + ".radius")
    prob.model.connect(name + ".thickness", com + ".thickness")
    prob.model.connect(name + ".t_over_c", com + ".t_over_c")   # else perf uses a garbage default

    prob.driver = om.ScipyOptimizeDriver(optimizer="SLSQP", tol=1e-6, maxiter=120)
    prob.model.add_objective(point_name + ".wing_perf.CD", scaler=1e2)
    prob.model.add_design_var("wing.twist_cp", lower=-8.0, upper=8.0)
    prob.model.add_design_var("wing.thickness_cp", lower=0.0004, upper=0.006, scaler=1e3)
    prob.model.add_design_var("alpha", lower=-4.0, upper=10.0)
    prob.model.add_constraint(point_name + ".L_equals_W", equals=0.0)
    prob.model.add_constraint(point_name + ".wing_perf.failure", upper=0.0)

    def val(key):                                 # OpenMDAO returns 1-element arrays
        return float(np.asarray(prob[key]).ravel()[0])

    prob.setup(check=False)
    prob.run_model()
    CD0 = val(point_name + ".wing_perf.CD")
    CL0 = val(point_name + ".wing_perf.CL")
    m0 = val("wing.structural_mass")
    prob.run_driver()

    CD = val(point_name + ".wing_perf.CD")
    CL = val(point_name + ".wing_perf.CL")
    return {
        "CD_init": CD0, "CL_init": CL0, "LD_init": CL0 / CD0 if CD0 else 0.0,
        "CD_opt": CD, "CL_opt": CL, "LD_opt": CL / CD if CD else 0.0,
        "struct_mass_init_kg": m0,
        "struct_mass_opt_kg": val("wing.structural_mass"),
        "twist_opt_deg": np.asarray(prob["wing.twist_cp"]).ravel().tolist(),
        "spar_thickness_opt_mm": (np.asarray(prob["wing.thickness_cp"]).ravel() * 1e3).tolist(),
        "alpha_opt_deg": val("alpha"),
        "failure_ks": val(point_name + ".wing_perf.failure"),
        "n_panels": (mesh.shape[0] - 1) * (mesh.shape[1] - 1),
    }
