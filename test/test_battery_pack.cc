// Copyright (c) 2026 Ronald Ponguillo-Intriago
// Licensed under the MIT License (see LICENSE at the root of this repo).
//
// Unit tests for BatteryPack: series/parallel scaling, constant-current /
// constant-voltage charging and the low-voltage cutoff. Pure C++, no Gazebo.

#include <algorithm>
#include <cmath>

#include <gtest/gtest.h>

#include "gz_ecm_battery_plugin/BatteryPack.hh"
#include "gz_ecm_battery_plugin/CubicSpline.hh"
#include "gz_ecm_battery_plugin/EscModel.hh"

using namespace gz_ecm_battery_plugin;

namespace
{
CubicSpline MakeNmcOcv()
{
  CubicSpline ocv;
  ocv.Build({0.0, 0.1, 0.5, 0.9, 1.0}, {3.0, 3.45, 3.72, 4.05, 4.2});
  return ocv;
}

EscModelParams MakeCell()
{
  EscModelParams p;
  p.capacityAh = 2.5;
  p.r0 = 0.03;
  p.r1 = 0.015;
  p.c1 = 3000.0;
  p.hystM = 0.01;
  p.hystM0 = 0.003;
  p.coulombicEff = 0.99;
  return p;
}
}  // namespace

TEST(BatteryPack, SingleCellWithoutLimitsMatchesEscModelExactly)
{
  EscModel cell;
  cell.Configure(MakeCell(), MakeNmcOcv());
  cell.Reset(0.8);
  BatteryPack pack;
  pack.Configure(MakeCell(), MakeNmcOcv(), PackParams{});
  pack.Reset(0.8);
  for (int k = 0; k < 2000; ++k)
  {
    const double i = (k % 400 < 200) ? 5.0 : 0.0;
    EXPECT_DOUBLE_EQ(pack.Step(i, false, 0.5), cell.Step(i, 0.5));
    EXPECT_DOUBLE_EQ(pack.StateOfCharge(), cell.z);
  }
}

TEST(BatteryPack, SeriesParallelScaleVoltageCurrentAndCapacity)
{
  PackParams pp;
  pp.seriesCells = 6;
  pp.parallelCells = 2;
  BatteryPack pack;
  pack.Configure(MakeCell(), MakeNmcOcv(), pp);
  pack.Reset(0.9);
  EscModel cell;
  cell.Configure(MakeCell(), MakeNmcOcv());
  cell.Reset(0.9);

  EXPECT_DOUBLE_EQ(pack.CapacityAh(), 5.0);
  for (int k = 0; k < 200; ++k)
  {
    // 20 A from the pack is 10 A per parallel string; 6 cells in series.
    const double vPack = pack.Step(20.0, false, 1.0);
    const double vCell = cell.Step(10.0, 1.0);
    EXPECT_NEAR(vPack, 6.0 * vCell, 1e-12);
  }
  EXPECT_DOUBLE_EQ(pack.StateOfCharge(), cell.z);
  // Coulomb counting at pack level: 20 A for 200 s from 5 Ah.
  EXPECT_NEAR(0.9 - pack.StateOfCharge(), 20.0 * 200.0 / (5.0 * 3600.0),
              1e-9);
}

TEST(BatteryPack, ConstantCurrentChargeStopsAtFull)
{
  PackParams pp;
  pp.chargeCurrent = 2.5;  // 1C, no voltage limit
  BatteryPack pack;
  pack.Configure(MakeCell(), MakeNmcOcv(), pp);
  pack.Reset(0.5);
  int steps = 0;
  while (!pack.ChargeComplete() && steps < 10000)
  {
    pack.Step(0.0, true, 1.0);
    ++steps;
  }
  EXPECT_TRUE(pack.ChargeComplete());
  EXPECT_DOUBLE_EQ(pack.StateOfCharge(), 1.0);
  // Charge is accepted with efficiency 0.99: 0.5 * 2.5 Ah / (0.99 * 2.5 A).
  EXPECT_NEAR(steps, 0.5 * 3600.0 / 0.99, 2.0);
  // Once complete, the charger delivers nothing.
  pack.Step(0.0, true, 1.0);
  EXPECT_DOUBLE_EQ(pack.ChargerCurrent(), 0.0);
}

TEST(BatteryPack, ConstantVoltagePhaseHoldsTheLimitAndTapers)
{
  PackParams pp;
  pp.seriesCells = 4;
  pp.chargeCurrent = 2.5;
  pp.chargeVoltageLimit = 4 * 4.2;
  pp.chargeTerminationCurrent = 0.125;  // C/20
  BatteryPack pack;
  pack.Configure(MakeCell(), MakeNmcOcv(), pp);
  pack.Reset(0.2);

  double vMax = 0.0;
  double lastCharger = 1e9;
  bool inCv = false;
  bool tapersMonotonically = true;
  int steps = 0;
  while (!pack.ChargeComplete() && steps < 20000)
  {
    const double v = pack.Step(0.0, true, 1.0);
    vMax = std::max(vMax, v);
    const double ic = pack.ChargerCurrent();
    if (ic < pp.chargeCurrent - 1e-9)
    {
      if (inCv && ic > lastCharger + 1e-6)
        tapersMonotonically = false;
      inCv = true;
      lastCharger = ic;
    }
    ++steps;
  }
  EXPECT_TRUE(pack.ChargeComplete());
  EXPECT_TRUE(inCv);
  EXPECT_TRUE(tapersMonotonically);
  EXPECT_LE(vMax, pp.chargeVoltageLimit + 1e-9);
  EXPECT_LT(pack.ChargerCurrent(), pp.chargeTerminationCurrent);
  EXPECT_GT(pack.StateOfCharge(), 0.95);
}

TEST(BatteryPack, ChargerFeedsTheLoadFirst)
{
  PackParams pp;
  pp.chargeCurrent = 2.0;
  BatteryPack pack;
  pack.Configure(MakeCell(), MakeNmcOcv(), pp);
  pack.Reset(0.5);
  // A 3 A load with a 2 A charger still discharges the pack by 1 A.
  pack.Step(3.0, true, 1.0);
  EXPECT_NEAR(pack.Current(), 1.0, 1e-12);
  EXPECT_NEAR(pack.ChargerCurrent(), 2.0, 1e-12);
  EXPECT_LT(pack.StateOfCharge(), 0.5);
}

TEST(BatteryPack, CutoffLatchesUntilAChargerIsConnected)
{
  PackParams pp;
  pp.seriesCells = 3;
  pp.cutoffVoltage = 3 * 3.3;
  pp.chargeCurrent = 2.5;
  BatteryPack pack;
  pack.Configure(MakeCell(), MakeNmcOcv(), pp);
  pack.Reset(0.3);

  int steps = 0;
  while (!pack.CutOff() && steps < 20000)
  {
    pack.Step(10.0, false, 1.0);
    ++steps;
  }
  ASSERT_TRUE(pack.CutOff());
  EXPECT_TRUE(pack.Depleted());
  EXPECT_GT(pack.StateOfCharge(), 0.0);  // cut off before the cell is empty

  // Latched: the load is no longer served, even though the rest voltage
  // recovers above the cutoff.
  const double z = pack.StateOfCharge();
  for (int k = 0; k < 600; ++k)
    pack.Step(10.0, false, 1.0);
  EXPECT_DOUBLE_EQ(pack.StateOfCharge(), z);
  EXPECT_TRUE(pack.CutOff());
  EXPECT_GT(pack.RestVoltage(), pp.cutoffVoltage);

  // Connecting the charger clears it.
  pack.Step(0.0, true, 1.0);
  EXPECT_FALSE(pack.CutOff());
  EXPECT_GT(pack.StateOfCharge(), z);
}

TEST(BatteryPack, NoCutoffByDefault)
{
  BatteryPack pack;
  pack.Configure(MakeCell(), MakeNmcOcv(), PackParams{});
  pack.Reset(0.05);
  for (int k = 0; k < 5000; ++k)
    pack.Step(10.0, false, 1.0);
  EXPECT_FALSE(pack.CutOff());
  EXPECT_DOUBLE_EQ(pack.StateOfCharge(), 0.0);
  EXPECT_TRUE(pack.Depleted());
}

TEST(EscModel, PredictVoltageMatchesStepWithoutAdvancingState)
{
  EscModel m;
  m.Configure(MakeCell(), MakeNmcOcv());
  m.Reset(0.7);
  for (int k = 0; k < 300; ++k)
  {
    const double i = (k % 100 < 50) ? 4.0 : -2.0;
    const double z = m.z;
    const double predicted = m.PredictVoltage(i);
    EXPECT_DOUBLE_EQ(m.z, z);
    EXPECT_DOUBLE_EQ(predicted, m.Step(i, 1.0));
  }
}
