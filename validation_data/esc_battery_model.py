"""ESC (Enhanced Self-Correcting) model of a Li-ion cell -- Plett (2015), Ch. 2.

Python reference implementation of the model the plugin runs in C++
(include/gz_ecm_battery_plugin/EscModel.hh): same equations, same state update
order. The validation scripts in this directory use it as the single source of
truth for the model.

Reference: Gregory L. Plett, *Battery Management Systems, Volume 1: Battery
Modeling*, Artech House, 2015, Ch. 2 (Equivalent-Circuit Models).

The default OCV(SOC) curve below is representative of an NMC/graphite Li-ion
cell (18650, about 3.6 V nominal, 4.2 V full), the usual chemistry of a
multirotor Li-ion/LiPo pack. An LiFePO4 curve would be much flatter.
"""

from dataclasses import dataclass, field

import numpy as np
from scipy.interpolate import interp1d

# OCV(SOC) of an 18650-type NMC/graphite Li-ion cell, V_nom = 3.6 V. The points
# follow the standard shape of NMC curves in the literature (e.g. the Chen 2020
# parameterization).
_NMC_SOC_POINTS = np.array([0.00, 0.05, 0.10, 0.20, 0.30, 0.40, 0.50,
                             0.60, 0.70, 0.80, 0.90, 0.95, 1.00])
_NMC_OCV_POINTS = np.array([3.00, 3.30, 3.45, 3.55, 3.62, 3.68, 3.72,
                             3.78, 3.85, 3.95, 4.08, 4.14, 4.20])

NMC_OCV_FUNC = interp1d(_NMC_SOC_POINTS, _NMC_OCV_POINTS, kind="cubic",
                         bounds_error=False,
                         fill_value=(_NMC_OCV_POINTS[0], _NMC_OCV_POINTS[-1]))


@dataclass
class ESCParams:
    """Cell parameters. The defaults describe the same LIR18650 cell as Gazebo's
    own demo (`examples/worlds/linear_battery_demo.sdf`, gz-sim8 branch: "Li-ion
    battery spec from LIR18650 datasheet"), so that the two models are compared
    on the SAME physical cell rather than on two cells with separately invented
    parameters.

    R0 + R1 = 0.07 Ohm, the total series resistance of Gazebo's linear model
    (`resistance` in the SDF). The ESC model splits that same resistance into an
    instantaneous part (R0) and a relaxation/diffusion part (R1 with its RC
    branch): the physical detail the linear model lacks by design.
    """

    capacity_ah: float = 2.5       # Q, same as <capacity> in Gazebo's demo
    r0_ohm: float = 0.050          # instantaneous series resistance [Ohm] (used if r0_func is None)
    r1_ohm: float = 0.020          # RC branch 1 resistance (slow diffusion) [Ohm] (used if r1_func is None)
    c1_farad: float = 4000.0       # RC branch 1 capacitance [F] (tau ~= 80 s, small cell)
    # RC branch 2 (optional; r2_ohm = 0 disables it). Motivated by the
    # validation against two independent measured datasets (Panasonic 18650PF
    # and Molicel 21700-P42A): both show the same pattern of large error only
    # at very low SOC / very high current, consistent with the literature: a
    # single RC branch does not separate the fast dynamic (charge transfer)
    # from the slow one (diffusion), and two branches reduce the maximum error
    # in published comparative studies.
    r2_ohm: float = 0.0            # RC branch 2 resistance (charge transfer, faster) [Ohm]
    c2_farad: float = 100.0        # RC branch 2 capacitance [F]
    hyst_m: float = 0.010          # M, dynamic hysteresis amplitude [V]
    hyst_m0: float = 0.003         # M0, instantaneous hysteresis amplitude [V]
    hyst_gamma: float = 50.0       # hysteresis decay rate
    coulombic_eff: float = 0.998   # eta, coulombic efficiency on charge
    ocv_func: callable = field(default=NMC_OCV_FUNC)
    # Optional R0(SOC) / R1(SOC): when given, they replace r0_ohm / r1_ohm.
    # None keeps the constants. Real cells have higher impedance at the SOC
    # extremes; validate_against_panasonic18650pf.py fits these curves.
    r0_func: callable = None
    r1_func: callable = None


class ESCModel:
    """ESC model with RC branches and dynamic + instantaneous hysteresis
    (Plett Ch. 2).

    Step by step: create an instance and call `step(i, dt)` every iteration;
    it keeps its own internal state (z, iR, h).

    Whole profile: `simulate(current_profile, dt)` runs the model over an
    array of currents and returns the trajectories.
    """

    def __init__(self, params: ESCParams, z0: float = 1.0):
        self.p = params
        self.q_as = params.capacity_ah * 3600.0  # Ah -> A*s
        self.z = z0
        self.i_r1 = 0.0
        self.i_r2 = 0.0
        self.h = 0.0
        self.s = 0.0

    def reset(self, z0: float = 1.0):
        self.z = z0
        self.i_r1 = 0.0
        self.i_r2 = 0.0
        self.h = 0.0
        self.s = 0.0

    @staticmethod
    def _f_rc(dt: float, r: float, c: float) -> float:
        # r <= 0 disables the branch (avoids a division by zero); its current
        # is held at 0 in step().
        if r <= 0.0:
            return 0.0
        return np.exp(-dt / (r * c))

    def step(self, current_a: float, dt: float) -> float:
        """Advance one time step. Positive `current_a` = discharge. Returns v[k]."""
        # eta (charge out / charge in) applies only while CHARGING, which with
        # the positive-discharge convention is current_a < 0; on discharge
        # eta = 1 (Plett 2015, Vol. 1, Ch. 2). Up to v1.3.0 this read
        # `current_a > 0`, i.e. it was applied to discharge; with eta = 1.0
        # (every validation) it had no effect.
        eta = self.p.coulombic_eff if current_a < 0 else 1.0
        soc_clamped = np.clip(self.z, 0.0, 1.0)
        r0 = self.p.r0_func(soc_clamped) if self.p.r0_func is not None else self.p.r0_ohm
        r1 = self.p.r1_func(soc_clamped) if self.p.r1_func is not None else self.p.r1_ohm
        r2 = self.p.r2_ohm

        if abs(current_a) > 1e-9:
            self.s = np.sign(current_a)

        v = (self.p.ocv_func(soc_clamped)
             + self.p.hyst_m0 * self.s
             + self.p.hyst_m * self.h
             - r1 * self.i_r1
             - r2 * self.i_r2
             - r0 * current_a)

        f1 = self._f_rc(dt, r1, self.p.c1_farad)
        f2 = self._f_rc(dt, r2, self.p.c2_farad)
        a_h = np.exp(-abs(eta * current_a * self.p.hyst_gamma * dt / self.q_as))

        self.z = float(np.clip(self.z - (eta * dt / self.q_as) * current_a, 0.0, 1.0))
        self.i_r1 = f1 * self.i_r1 + (1 - f1) * current_a if r1 > 0.0 else 0.0
        self.i_r2 = f2 * self.i_r2 + (1 - f2) * current_a if r2 > 0.0 else 0.0
        self.h = float(np.clip(a_h * self.h - (1 - a_h) * np.sign(current_a), -1.0, 1.0))

        return float(v)

    def simulate(self, current_profile: np.ndarray, dt: float, z0: float = 1.0):
        """Run the model over a whole current profile."""
        self.reset(z0)
        n = len(current_profile)
        t = np.arange(n) * dt
        v = np.zeros(n)
        z = np.zeros(n)
        for k in range(n):
            v[k] = self.step(float(current_profile[k]), dt)
            z[k] = self.z
        return t, v, z
