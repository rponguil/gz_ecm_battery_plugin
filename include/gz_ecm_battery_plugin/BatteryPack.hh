// Copyright (c) 2026 Ronald Ponguillo-Intriago
// Licensed under the MIT License (see LICENSE at the root of this repo).
//
// A pack of identical cells built around one EscModel, plus the two things a
// real battery system adds on top of the cell: a charger (constant current,
// then constant voltage) and a low-voltage cutoff.
//
// Header-only and free of Gazebo dependencies, like EscModel.hh, so it can be
// unit-tested and reused outside the simulator.
//
// Conventions: currents are pack currents in A, positive = discharge.
// Voltages are pack terminal voltages in V.

#ifndef GZ_ECM_BATTERY_PLUGIN_BATTERYPACK_HH_
#define GZ_ECM_BATTERY_PLUGIN_BATTERYPACK_HH_

#include <algorithm>
#include <cmath>

#include "gz_ecm_battery_plugin/CubicSpline.hh"
#include "gz_ecm_battery_plugin/EscModel.hh"

namespace gz_ecm_battery_plugin
{
/// \brief Pack-level configuration. Defaults describe a single cell with no
/// charger limits and no cutoff, i.e. exactly the bare EscModel.
struct PackParams
{
  /// \brief Cells in series. Pack voltage = seriesCells x cell voltage.
  int seriesCells{1};

  /// \brief Cells in parallel. Each cell carries 1/parallelCells of the
  /// pack current; pack capacity = parallelCells x cell capacity.
  int parallelCells{1};

  /// \brief Pack terminal voltage below which the battery is cut off while
  /// discharging [V]. <= 0 disables the cutoff.
  double cutoffVoltage{0.0};

  /// \brief Charger current in the constant-current phase [A, > 0].
  double chargeCurrent{0.0};

  /// \brief Charger voltage limit (constant-voltage phase) [V]. <= 0 means
  /// constant current until the state of charge reaches 1.
  double chargeVoltageLimit{0.0};

  /// \brief Charging ends when the charger current falls below this value
  /// during the constant-voltage phase [A]. <= 0 uses chargeCurrent / 10.
  double chargeTerminationCurrent{0.0};
};

/// \brief Pack of identical cells with charger and cutoff logic.
class BatteryPack
{
  /// \brief Configure the cell model and the pack. Call Reset() afterwards.
  public: void Configure(const EscModelParams &_cell, CubicSpline _ocv,
                         const PackParams &_pack)
  {
    this->pack = _pack;
    this->pack.seriesCells = std::max(1, this->pack.seriesCells);
    this->pack.parallelCells = std::max(1, this->pack.parallelCells);
    this->cellCapacityAh = _cell.capacityAh;
    this->cell.Configure(_cell, std::move(_ocv));
  }

  /// \brief Access to the cell model, e.g. to install SOC-dependent R0/R1.
  public: EscModel &Cell() { return this->cell; }

  /// \brief Read-only access to the cell model.
  public: const EscModel &Cell() const { return this->cell; }

  /// \brief Reset the state of charge and clear the cutoff and charge flags.
  public: void Reset(double _z0)
  {
    this->cell.Reset(std::clamp(_z0, 0.0, 1.0));
    this->cutOff = false;
    this->chargeComplete = false;
    this->current = 0.0;
    this->chargerCurrent = 0.0;
  }

  /// \brief Advance one step.
  /// \param[in] _loadCurrentA Pack current drawn by the loads [A, >= 0].
  /// \param[in] _charging Whether the charger is connected.
  /// \param[in] _dt Time step [s].
  /// \return Pack terminal voltage [V].
  public: double Step(double _loadCurrentA, bool _charging, double _dt)
  {
    const double ns = this->pack.seriesCells;
    const double np = this->pack.parallelCells;
    double load = std::max(_loadCurrentA, 0.0);

    // A cut-off pack delivers no current until a charger is connected.
    if (this->cutOff && !_charging)
      load = 0.0;

    double net = load;
    this->chargerCurrent = 0.0;
    if (_charging)
    {
      this->cutOff = false;
      if (!this->chargeComplete)
        net = load - this->ChargerCurrentLimit(load);
      this->chargerCurrent = load - net;
    }
    else
    {
      this->chargeComplete = false;
    }

    const double vCell = this->cell.Step(net / np, _dt);
    const double vPack = ns * vCell;
    this->current = net;

    if (_charging && !this->chargeComplete)
    {
      const bool full = this->cell.z >= 1.0;
      const bool tapered = this->pack.chargeVoltageLimit > 0.0 &&
          this->chargerCurrent < this->TerminationCurrent() &&
          vPack >= this->pack.chargeVoltageLimit - 1e-6;
      if (full || tapered)
        this->chargeComplete = true;
    }

    if (!_charging && this->pack.cutoffVoltage > 0.0 && net > 0.0 &&
        vPack < this->pack.cutoffVoltage)
    {
      this->cutOff = true;
    }
    return vPack;
  }

  /// \brief Terminal voltage at zero current, without advancing the state.
  public: double RestVoltage() const
  {
    return this->pack.seriesCells * this->cell.PredictVoltage(0.0);
  }

  /// \brief Pack open-circuit voltage at the current state of charge [V].
  public: double OpenCircuitVoltage() const
  {
    return this->pack.seriesCells * this->cell.OpenCircuitVoltage();
  }

  /// \brief State of charge in [0, 1].
  public: double StateOfCharge() const { return this->cell.z; }

  /// \brief Pack capacity [Ah].
  public: double CapacityAh() const
  {
    return this->cellCapacityAh * this->pack.parallelCells;
  }

  /// \brief Net pack current of the last step [A, positive = discharge].
  public: double Current() const { return this->current; }

  /// \brief Current delivered by the charger in the last step [A, >= 0].
  public: double ChargerCurrent() const { return this->chargerCurrent; }

  /// \brief True once the cutoff voltage has been crossed while discharging.
  /// Latched until a charger is connected.
  public: bool CutOff() const { return this->cutOff; }

  /// \brief True when the pack can no longer supply its loads: cut off, or
  /// state of charge at zero.
  public: bool Depleted() const
  {
    return this->cutOff || this->cell.z <= 0.0;
  }

  /// \brief True when the charger has finished (state of charge 1, or the
  /// constant-voltage current fell below the termination current).
  public: bool ChargeComplete() const { return this->chargeComplete; }

  /// \brief Pack configuration.
  public: const PackParams &Params() const { return this->pack; }

  /// \brief Charger current for this step: constant current, reduced so that
  /// the terminal voltage does not exceed the charge voltage limit.
  private: double ChargerCurrentLimit(double _load) const
  {
    double iCharger = std::max(this->pack.chargeCurrent, 0.0);
    const double vLimCell =
        this->pack.chargeVoltageLimit / this->pack.seriesCells;
    const double r0 = this->cell.SeriesResistance();
    if (this->pack.chargeVoltageLimit > 0.0 && r0 > 1e-9)
    {
      // Cell voltage is linear in the cell current at this step:
      // v(i) = v(0^-) - r0 * i, with the hysteresis sign of a charge.
      const double np = this->pack.parallelCells;
      const double vAtZero = this->cell.PredictVoltage(-1e-6) - r0 * 1e-6;
      const double iCellMin = (vAtZero - vLimCell) / r0;  // most negative
      const double netMin = iCellMin * np;                // pack current
      iCharger = std::clamp(_load - netMin, 0.0, iCharger);
    }
    return iCharger;
  }

  /// \brief Termination current of the constant-voltage phase [A].
  private: double TerminationCurrent() const
  {
    if (this->pack.chargeTerminationCurrent > 0.0)
      return this->pack.chargeTerminationCurrent;
    return 0.1 * std::max(this->pack.chargeCurrent, 0.0);
  }

  private: EscModel cell;
  private: PackParams pack;
  private: double cellCapacityAh{0.0};
  private: double current{0.0};
  private: double chargerCurrent{0.0};
  private: bool cutOff{false};
  private: bool chargeComplete{false};
};
}  // namespace gz_ecm_battery_plugin

#endif
