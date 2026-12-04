#!/usr/bin/env python3
"""External validation of the ESC model against REAL published data.

Dataset: Kollmeyer, Phillip (2018), "Panasonic 18650PF Li-ion Battery Data",
Mendeley Data, V1, doi: 10.17632/wykht8y7tg.1 -- a real 18650PF cell, 2.9 Ah,
HPPC tests (0.5/1/2/4/6C) and a C/20 discharge at 25 degC. Downloaded from
https://github.com/fededc88/Panasonic-18650PF-Data (mirror of the same dataset).

This is NOT a circular comparison against our own Python reference model
(esc_battery_model.py): it is against voltage MEASURED on a real cell by a
third party (Univ. Wisconsin-Madison / McMaster). Method:

1. OCV(SOC): pseudo-OCV of the slow C/20 test, the average of its discharge
   and charge branches (see extract_ocv_curve).
2. R0, R1, C1: fitted from the real HPPC pulses (instantaneous voltage step at
   the start of the pulse -> R0; exponential relaxation after the pulse ->
   R1, C1), neither assumed nor copied from the literature.
3. The ESC model (the ESCModel class of esc_battery_model.py, not rewritten)
   runs with these REAL parameters on the REAL current profile of the HPPC
   file, and the simulated voltage is compared with the measured one.

Requires numpy, scipy and matplotlib (see requirements.txt).
"""

import os
import sys

import matplotlib
import numpy as np
from scipy.io import loadmat
from scipy.optimize import curve_fit

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS_DIR = os.path.join(HERE, "results")

# Reuse the ESCModel class (the same source of truth the C++ plugin ports)
# instead of reimplementing the math a third time. The Python reference implementation of the ESC model ships in this directory
# (esc_battery_model.py) so the validation is reproducible from a clean clone.
sys.path.insert(0, HERE)
from esc_battery_model import ESCModel, ESCParams  # noqa: E402
from paper_numbers import record


def load_meas(path):
    d = loadmat(path)
    m = d["meas"][0, 0]
    return {
        "t": m["Time"].flatten().astype(float),
        "v": m["Voltage"].flatten().astype(float),
        "i": m["Current"].flatten().astype(float),  # dataset: negative = discharge
        "ah": m["Ah"].flatten().astype(float),
    }


def extract_ocv_curve(c20, n_points=41):
    """Pseudo-OCV(SOC) of the C/20 test: average of its discharge and charge
    branches.

    SOC = 1 + Ah / measured capacity. The C/20 file holds a discharge (I < 0
    in the dataset's convention), a rest and a charge (I > 0) that reaches
    SOC ~0.88. Each branch is interpolated separately onto the grid and the
    curve is their average, which cancels the ohmic drop and the hysteresis
    to first order (the C/20 method of Plett 2015, Vol. 1, Ch. 2). Rest
    samples (I = 0) are left out.

    Above the highest SOC of the charge only the discharge branch exists. It
    is shifted up by the half-gap between the branches, interpolated linearly
    from its value at the end of the charge branch to the offset measured at
    the start of the discharge (the voltage of the rest that precedes it
    minus the first discharge voltage), so that the curve stays continuous
    and rises to the measured rest voltage of the full cell.

    Up to v1.3.0 the discharge, rest and charge samples were sorted together
    and interpolated as one set: each grid point took whichever neighbouring
    sample came first, and at SOC = 0 the value depended on how np.argsort
    ordered 62 tied samples (which changes with the numpy version and the
    CPU).
    """
    capacity_measured = abs(c20["ah"].min())
    soc = 1.0 + c20["ah"] / capacity_measured
    soc_grid = np.linspace(0.0, 1.0, n_points)

    def branch(mask, at):
        order = np.argsort(soc[mask], kind="stable")
        return np.interp(at, soc[mask][order], c20["v"][mask][order])

    discharge = c20["i"] < 0.0
    charge = c20["i"] > 0.0
    v_dis = branch(discharge, soc_grid)
    v_chg = branch(charge, soc_grid)

    # Half-gap at the end of the charge branch, and offset at the start of
    # the discharge, measured from the rest that precedes it.
    soc_end = soc[charge].max()
    offset_end = 0.5 * (branch(charge, soc_end) - branch(discharge, soc_end))
    first = int(np.argmax(discharge))
    rest = np.abs(c20["i"][:first]) < 1e-3
    soc_top = soc[:first][rest].mean()
    offset_top = c20["v"][:first][rest][-1] - branch(discharge, soc_top)
    offset = offset_end + (offset_top - offset_end) * (
        (soc_grid - soc_end) / (soc_top - soc_end))

    covered = soc_grid <= soc_end
    v_grid = np.where(covered, 0.5 * (v_dis + v_chg), v_dis + offset)
    return soc_grid, v_grid, capacity_measured


def find_pulses(hppc, i_threshold=0.5, min_len=5):
    """Detect contiguous segments of non-zero current (pulses)."""
    active = np.abs(hppc["i"]) > i_threshold
    edges = np.diff(active.astype(int))
    starts = np.where(edges == 1)[0] + 1
    ends = np.where(edges == -1)[0] + 1
    if active[0]:
        starts = np.insert(starts, 0, 0)
    if active[-1]:
        ends = np.append(ends, len(active))
    pulses = [(s, e) for s, e in zip(starts, ends) if (e - s) >= min_len]
    return pulses


def fit_r0_r1_c1_per_pulse(hppc, pulses, capacity_ah, rest_after_s=25.0):
    """Fit R0 (instantaneous step) and R1/C1 (exponential relaxation after
    the pulse) for EACH pulse, together with the SOC at the pulse, so that
    R0(SOC)/R1(SOC) curves can be built instead of a single global median
    that ignores the higher resistance at the SOC extremes."""
    r0_list, r1_list, tau_list, soc_list_r0, soc_list_r1 = [], [], [], [], []
    t, v, i, ah = hppc["t"], hppc["v"], hppc["i"], hppc["ah"]

    for (s, e) in pulses:
        if s < 2 or e + 5 >= len(t):
            continue
        i_pulse = i[s:e].mean()
        if abs(i_pulse) < 1.0:
            continue  # skip very small pulses: noise dominates the fit

        # R0: voltage step between the first sample of the pulse and the
        # rest sample just before it.
        v_rest_before = v[s - 1]
        v_pulse_start = v[s]
        r0 = abs((v_rest_before - v_pulse_start) / i_pulse)
        if not (0.005 < r0 < 0.5):
            continue  # discard non-physical fits (noise / dataset edge)
        soc_at_pulse = 1.0 + ah[s] / capacity_ah
        r0_list.append(r0)
        soc_list_r0.append(soc_at_pulse)

        # R1, C1: exponential relaxation of v towards v_final after the pulse.
        dt = np.median(np.diff(t[s:e + 200])) if e + 200 < len(t) else 0.1
        n_rest = int(rest_after_s / max(dt, 1e-3))
        n_rest = min(n_rest, len(t) - e - 1)
        if n_rest < 10:
            continue
        t_rel = t[e:e + n_rest] - t[e]
        v_rel = v[e:e + n_rest]
        v_inf = v_rel[-1]

        def relax(tt, dv0, tau):
            return v_inf + dv0 * np.exp(-tt / tau)

        try:
            dv0_guess = v_rel[0] - v_inf
            popt, _ = curve_fit(
                relax, t_rel, v_rel,
                p0=[dv0_guess, 20.0],
                bounds=([-2.0, 0.5], [2.0, 500.0]),
                maxfev=2000)
            dv0, tau = popt
            r1 = abs(dv0 / i_pulse)
            if 0.001 < r1 < 0.5 and 1.0 < tau < 300.0:
                r1_list.append(r1)
                tau_list.append(tau)
                soc_list_r1.append(soc_at_pulse)
        except RuntimeError:
            continue

    c1 = float(np.median(tau_list)) / float(np.median(r1_list))
    return (np.array(soc_list_r0), np.array(r0_list),
            np.array(soc_list_r1), np.array(r1_list), c1)


def fit_two_rc_branches_per_pulse(hppc, pulses, rest_after_s=90.0,
                                   tau1_bounds=(15.0, 300.0),
                                   tau2_bounds=(0.5, 15.0)):
    """Like fit_r0_r1_c1_per_pulse, but fits the post-pulse relaxation with
    TWO exponentials (two RC branches) instead of one:
    v(t) = v_inf + dv1*exp(-t/tau1) + dv2*exp(-t/tau2), with tau1 (slow
    branch, diffusion) >> tau2 (fast branch, charge transfer) enforced by the
    bounds, which removes the ambiguity of which exponential is which branch.
    Motivated by both measured datasets (Panasonic 18650PF, Molicel
    21700-P42A) showing the same pattern of large error only at low SOC / high
    current with a single RC branch. It needs a longer rest window than the
    one-branch fit (to resolve TWO time constants); pulses without enough rest
    after them simply do not contribute, as in the one-branch fit.

    Returns per-pulse arrays r0, r1, tau1, r2, tau2 (no SOC binning; the
    global median of each is used)."""
    r0_list, r1_list, tau1_list, r2_list, tau2_list = [], [], [], [], []
    t, v, i = hppc["t"], hppc["v"], hppc["i"]

    for (s, e) in pulses:
        if s < 2 or e + 5 >= len(t):
            continue
        i_pulse = i[s:e].mean()
        if abs(i_pulse) < 1.0:
            continue

        r0 = abs((v[s - 1] - v[s]) / i_pulse)
        if not (0.005 < r0 < 0.5):
            continue

        dt = np.median(np.diff(t[s:e + 200])) if e + 200 < len(t) else 0.1
        n_rest = int(rest_after_s / max(dt, 1e-3))
        n_rest = min(n_rest, len(t) - e - 1)
        if n_rest < 30:
            continue
        t_rel = t[e:e + n_rest] - t[e]
        v_rel = v[e:e + n_rest]
        v_inf = v_rel[-1]
        dv0_guess = v_rel[0] - v_inf

        def relax2(tt, dv1, tau1, dv2, tau2):
            return v_inf + dv1 * np.exp(-tt / tau1) + dv2 * np.exp(-tt / tau2)

        try:
            popt, _ = curve_fit(
                relax2, t_rel, v_rel,
                p0=[dv0_guess * 0.6, 30.0, dv0_guess * 0.4, 3.0],
                bounds=([-2.0, tau1_bounds[0], -2.0, tau2_bounds[0]],
                        [2.0, tau1_bounds[1], 2.0, tau2_bounds[1]]),
                maxfev=4000)
            dv1, tau1, dv2, tau2 = popt
            r1 = abs(dv1 / i_pulse)
            r2 = abs(dv2 / i_pulse)
            if 0.0005 < r1 < 0.5 and 0.0005 < r2 < 0.5:
                r0_list.append(r0)
                r1_list.append(r1)
                tau1_list.append(tau1)
                r2_list.append(r2)
                tau2_list.append(tau2)
        except RuntimeError:
            continue

    return {
        "r0": np.array(r0_list), "r1": np.array(r1_list),
        "tau1": np.array(tau1_list), "r2": np.array(r2_list),
        "tau2": np.array(tau2_list),
    }


def build_soc_curve(soc_vals, y_vals, bin_width=0.05, min_points=2):
    """Group (soc, y) into SOC bins (rounded to bin_width) and take the
    median per bin, which is more robust than fitting a spline to noisy
    individual points. Returns sorted (soc_grid, y_grid), or None when the SOC
    coverage is too thin for a useful curve."""
    binned = {}
    for soc, y in zip(soc_vals, y_vals):
        key = round(soc / bin_width) * bin_width
        binned.setdefault(key, []).append(y)
    if len(binned) < min_points:
        return None
    socs_sorted = sorted(binned.keys())
    y_sorted = [float(np.median(binned[k])) for k in socs_sorted]
    return np.array(socs_sorted), np.array(y_sorted)


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)

    c20 = load_meas(os.path.join(HERE, "c20_ocv_25degC.mat"))
    hppc = load_meas(os.path.join(HERE, "hppc_25degC.mat"))

    soc_grid, v_grid, capacity_ah_c20 = extract_ocv_curve(c20)
    print(f"Measured capacity (C/20, file of 05-08-17): "
          f"{capacity_ah_c20:.3f} Ah")

    # The cell degrades between test sessions (dataset README, step 11: 1C
    # capacity falls from 2.8 Ah to 2.3 Ah after ~110 cycles). The HPPC file
    # (03-11-17) and the C/20 file used for the OCV curve (05-08-17) are from
    # sessions about two months apart. Checked: the total discharge within the
    # HPPC file is 2.773 Ah, 6.6 % less than the 2.968 Ah of the C/20 file.
    # Converting the HPPC Ah to SOC with the C/20 capacity carries that 6.6 %
    # error, amplified at low SOC where the OCV curve is steep, which is
    # exactly the growing error seen in the first runs. The reference SOC
    # therefore uses the capacity measured WITHIN the HPPC file; the shape of
    # the C/20 OCV curve is still reused, normalized to a 0-1 fractional SOC,
    # which is insensitive to this capacity mismatch.
    capacity_ah_hppc = float(abs(hppc["ah"].min()))
    print(f"Capacity within the HPPC file: {capacity_ah_hppc:.3f} Ah "
          f"({(capacity_ah_c20 - capacity_ah_hppc) / capacity_ah_c20 * 100:.1f}% "
          f"less than C/20: degradation between test sessions)")
    capacity_ah = capacity_ah_hppc

    pulses = find_pulses(hppc)
    print(f"HPPC pulses detected: {len(pulses)}")
    soc_r0, r0_vals, soc_r1, r1_vals, c1 = fit_r0_r1_c1_per_pulse(
        hppc, pulses, capacity_ah)
    print(f"R0: {len(r0_vals)} pulses fitted, range "
          f"[{r0_vals.min():.4f}, {r0_vals.max():.4f}] Ohm")
    print(f"R1: {len(r1_vals)} pulses fitted, range "
          f"[{r1_vals.min():.4f}, {r1_vals.max():.4f}] Ohm")
    print(f"Derived C1 (median tau / median R1): {c1:.1f} F")

    from scipy.interpolate import interp1d
    ocv_func = interp1d(soc_grid, v_grid, kind="cubic",
                         bounds_error=False,
                         fill_value=(v_grid[0], v_grid[-1]))

    r0_curve = build_soc_curve(soc_r0, r0_vals)
    r1_curve = build_soc_curve(soc_r1, r1_vals)
    r0_func = r1_func = None
    r0_soc_grid = r0_soc_vals = r1_soc_grid = r1_soc_vals = None
    if r0_curve is not None:
        r0_soc_grid, r0_soc_vals = r0_curve
        r0_func = interp1d(r0_soc_grid, r0_soc_vals, kind="linear",
                            bounds_error=False,
                            fill_value=(r0_soc_vals[0], r0_soc_vals[-1]))
        print(f"R0(SOC): curve with {len(r0_soc_grid)} bins: "
              f"{dict(zip(np.round(r0_soc_grid, 2), np.round(r0_soc_vals, 4)))}")
    if r1_curve is not None:
        r1_soc_grid, r1_soc_vals = r1_curve
        r1_func = interp1d(r1_soc_grid, r1_soc_vals, kind="linear",
                            bounds_error=False,
                            fill_value=(r1_soc_vals[0], r1_soc_vals[-1]))

    r0_median = float(np.median(r0_vals))
    r1_median = float(np.median(r1_vals))
    params = ESCParams(
        capacity_ah=capacity_ah,
        r0_ohm=r0_median,   # fallback if r0_func is None (should not happen here)
        r1_ohm=r1_median,
        c1_farad=c1,
        hyst_m=0.0,   # not fitted here; see the limitations in the README
        hyst_m0=0.0,
        coulombic_eff=1.0,
        ocv_func=ocv_func,
        r0_func=r0_func,
        r1_func=r1_func,
    )

    # REAL current profile of the whole HPPC file (sign inverted: the dataset
    # uses negative = discharge, our model positive = discharge).
    t_real = hppc["t"]
    i_real = -hppc["i"]
    v_real = hppc["v"]
    ah_real = hppc["ah"]

    dt_arr = np.diff(t_real, prepend=t_real[0])
    dt_arr[0] = dt_arr[1] if len(dt_arr) > 1 else 0.1

    # Reference SOC (ground truth) straight from the measured Ah. This HPPC
    # file logs only the pulses, not the discharges BETWEEN groups of pulses
    # (dataset README, separate "dis5_10p" file). The Ah counter DOES include
    # them (checked: jumps of up to -0.18 Ah between groups), but integrating
    # only the current present in THIS file underestimates the real discharge
    # and the simulated voltage drifts above the measured one. z is therefore
    # anchored to the real Ah at every step, while R1 and the hysteresis keep
    # evolving with the model's own dynamics: this validates the impedance
    # response (R0/R1/OCV), not the charge integration (trivial when the full
    # current is available, which is what this file lacks).
    soc_reference = 1.0 + ah_real / capacity_ah

    model = ESCModel(params, z0=1.0)
    v_sim = np.zeros_like(v_real)
    for k in range(len(t_real)):
        model.z = float(np.clip(soc_reference[k], 0.0, 1.0))
        v_sim[k] = model.step(float(i_real[k]), float(dt_arr[k]))

    error_mv = (v_sim - v_real) * 1000.0
    rmse_mv = float(np.sqrt(np.mean(error_mv**2)))
    max_err_mv = float(np.max(np.abs(error_mv)))
    record("panasonic.rmse_cross_session_mv", rmse_mv, "mV",
           "separate-session C/20 OCV, R0(z)/R1(z) curves, 1 RC branch")
    print(f"\nRMSE vs. measured cell (1 RC branch): {rmse_mv:.2f} mV")
    print(f"Maximum error (1 RC branch): {max_err_mv:.2f} mV")

    # --- Experiment: 2 RC branches (motivated by the same error pattern at
    # low SOC / high current in two independent measured datasets) ---
    fit2 = fit_two_rc_branches_per_pulse(hppc, pulses)
    n2 = len(fit2["r0"])
    print(f"\n--- 2 RC branches: {n2} pulses with a resolved bi-exponential "
          f"relaxation ---")
    if n2 >= 5:
        r0_2, r1_2, r2_2 = (float(np.median(fit2["r0"])),
                             float(np.median(fit2["r1"])),
                             float(np.median(fit2["r2"])))
        c1_2 = float(np.median(fit2["tau1"])) / r1_2
        c2_2 = float(np.median(fit2["tau2"])) / r2_2
        print(f"R0={r0_2:.4f} Ohm, R1={r1_2:.4f} Ohm (median tau1="
              f"{np.median(fit2['tau1']):.1f}s), C1={c1_2:.1f} F, "
              f"R2={r2_2:.4f} Ohm (median tau2={np.median(fit2['tau2']):.1f}s), "
              f"C2={c2_2:.1f} F")

        params_2rc = ESCParams(
            capacity_ah=capacity_ah, r0_ohm=r0_2, r1_ohm=r1_2, c1_farad=c1_2,
            r2_ohm=r2_2, c2_farad=c2_2, hyst_m=0.0, hyst_m0=0.0,
            coulombic_eff=1.0, ocv_func=ocv_func)
        model_2rc = ESCModel(params_2rc, z0=1.0)
        v_sim_2rc = np.zeros_like(v_real)
        for k in range(len(t_real)):
            model_2rc.z = float(np.clip(soc_reference[k], 0.0, 1.0))
            v_sim_2rc[k] = model_2rc.step(float(i_real[k]), float(dt_arr[k]))
        error_2rc_mv = (v_sim_2rc - v_real) * 1000.0
        rmse_2rc_mv = float(np.sqrt(np.mean(error_2rc_mv**2)))
        max_err_2rc_mv = float(np.max(np.abs(error_2rc_mv)))
        print(f"RMSE vs. measured cell (2 RC branches): {rmse_2rc_mv:.2f} mV "
              f"(1 branch: {rmse_mv:.2f} mV)")
        print(f"Maximum error (2 RC branches): {max_err_2rc_mv:.2f} mV "
              f"(1 branch: {max_err_mv:.2f} mV)")

        fig2, ax2 = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
        ax2[0].plot(t_real / 3600, v_real, "k", lw=1.0, label="Measured (real cell)")
        ax2[0].plot(t_real / 3600, v_sim, "steelblue", lw=0.8, ls="--",
                     label=f"1 RC branch (RMSE={rmse_mv:.1f} mV)")
        ax2[0].plot(t_real / 3600, v_sim_2rc, "darkorange", lw=0.8, ls=":",
                     label=f"2 RC branches (RMSE={rmse_2rc_mv:.1f} mV)")
        ax2[0].set_ylabel("Voltage [V]")
        ax2[0].legend(fontsize=9)
        ax2[0].set_title("Panasonic 18650PF: one vs. two RC branches against the measured cell")
        ax2[0].grid(alpha=0.3)
        ax2[1].plot(t_real / 3600, error_mv, "steelblue", lw=0.5, label="1 RC branch")
        ax2[1].plot(t_real / 3600, error_2rc_mv, "darkorange", lw=0.5, label="2 RC branches")
        ax2[1].axhline(0, color="k", lw=0.5)
        ax2[1].set_ylabel("Error [mV]")
        ax2[1].set_xlabel("Time [h]")
        ax2[1].legend(fontsize=9)
        ax2[1].grid(alpha=0.3)
        plt.tight_layout()
        plt.savefig(os.path.join(RESULTS_DIR, "panasonic_1rc_vs_2rc.png"),
                    dpi=130, bbox_inches="tight")
    else:
        print("Too few pulses with a resolved bi-exponential relaxation "
              "(< 5); no two-RC comparison for this dataset.")

    csv_path = os.path.join(RESULTS_DIR, "validation_vs_panasonic18650pf.csv")
    np.savetxt(csv_path,
               np.column_stack([t_real, i_real, v_real, v_sim, error_mv,
                                 soc_reference]),
               header="t_s,current_a,v_measured,v_simulated,error_mv,soc_reference",
               delimiter=",", comments="")

    # OCV curve and fitted parameters, so that the C++ validation harness
    # (validate_cpp_plugin.cc) uses EXACTLY the same values without
    # reimplementing the extraction and the fit in C++.
    ocv_csv_path = os.path.join(RESULTS_DIR, "fitted_ocv_curve.csv")
    np.savetxt(ocv_csv_path, np.column_stack([soc_grid, v_grid]),
               header="soc,voltage", delimiter=",", comments="")
    params_path = os.path.join(RESULTS_DIR, "fitted_params.csv")
    with open(params_path, "w") as f:
        f.write("param,value\n")
        f.write(f"capacity_ah,{capacity_ah}\n")
        f.write(f"r0_ohm,{r0_median}\n")  # fallback; the C++ harness uses the curve if present
        f.write(f"r1_ohm,{r1_median}\n")
        f.write(f"c1_farad,{c1}\n")

    if r0_soc_grid is not None:
        np.savetxt(os.path.join(RESULTS_DIR, "fitted_r0_curve.csv"),
                   np.column_stack([r0_soc_grid, r0_soc_vals]),
                   header="soc,r0_ohm", delimiter=",", comments="")
    if r1_soc_grid is not None:
        np.savetxt(os.path.join(RESULTS_DIR, "fitted_r1_curve.csv"),
                   np.column_stack([r1_soc_grid, r1_soc_vals]),
                   header="soc,r1_ohm", delimiter=",", comments="")

    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    axes[0].plot(t_real / 3600, i_real, "C1", lw=0.8)
    axes[0].set_ylabel("Current [A]")
    axes[0].set_title(
        "ESC model vs. measured Panasonic 18650PF cell "
        "(Kollmeyer, Mendeley Data, doi:10.17632/wykht8y7tg.1)")
    axes[0].grid(alpha=0.3)

    axes[1].plot(t_real / 3600, v_real, "k", lw=1.0, label="Measured (real cell)")
    axes[1].plot(t_real / 3600, v_sim, "steelblue", lw=0.8, ls="--",
                 label="ESC model (R0/R1/C1/OCV fitted from this same dataset)")
    axes[1].set_ylabel("Voltage [V]")
    axes[1].legend(fontsize=9)
    axes[1].grid(alpha=0.3)

    axes[2].plot(t_real / 3600, error_mv, "purple", lw=0.6)
    axes[2].axhline(0, color="k", lw=0.5)
    axes[2].set_ylabel("Error [mV]")
    axes[2].set_xlabel("Time [h]")
    axes[2].set_title(f"RMSE = {rmse_mv:.1f} mV | max. error = {max_err_mv:.1f} mV")
    axes[2].grid(alpha=0.3)

    plt.tight_layout()
    fig_path = os.path.join(RESULTS_DIR, "validation_vs_panasonic18650pf.png")
    plt.savefig(fig_path, dpi=130, bbox_inches="tight")
    print(f"\nCSV: {csv_path}")
    print(f"Figure: {fig_path}")

    print("\n--- Fitted parameters (for the plugin SDF) ---")
    print(f"capacity_ah = {capacity_ah:.3f}")
    print(f"r0_ohm (median, fallback) = {r0_median:.4f}")
    print(f"r1_ohm (median, fallback) = {r1_median:.4f}")
    print(f"c1_farad = {c1:.1f}")


if __name__ == "__main__":
    main()
