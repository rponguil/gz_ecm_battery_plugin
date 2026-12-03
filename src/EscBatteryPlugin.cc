// Copyright (c) 2026 Ronald Ponguillo-Intriago
// Licensed under the MIT License (see LICENSE at the root of this repo).
//
// ESC (Enhanced Self-Correcting) model math ported from the validated Python
// reference implementation in validation_data/esc_battery_model.py
// (ESCModel.step), itself a port of Plett (2015) Chapter 2. Same equations,
// same state update order -- see that file's docstring for the full citation
// and derivation notes.
//
// gz-sim integration scaffolding (Configure/PreUpdate/Update/PostUpdate,
// common::Battery consumer bookkeeping, BatterySoC component, BatteryState
// publisher, draining and recharge topics) follows the structure and the SDF
// interface of gz-sim's own LinearBatteryPlugin.cc (Apache-2.0, Open Source
// Robotics Foundation).

#include "gz_ecm_battery_plugin/EscBatteryPlugin.hh"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

#include <gz/msgs/battery_state.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>

#include <gz/common/Battery.hh>
#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Element.hh>

#include "gz/sim/Conversions.hh"
#include "gz/sim/Model.hh"
#include "gz/sim/components/BatteryPowerLoad.hh"
#include "gz/sim/components/BatterySoC.hh"
#include "gz/sim/components/Joint.hh"
#include "gz/sim/components/JointForceCmd.hh"
#include "gz/sim/components/JointVelocityCmd.hh"
#include "gz/sim/components/Name.hh"

#include "gz_ecm_battery_plugin/BatteryPack.hh"
#include "gz_ecm_battery_plugin/CubicSpline.hh"
#include "gz_ecm_battery_plugin/EscModel.hh"

using namespace gz_ecm_battery_plugin;

namespace gz_ecm_battery_plugin
{
class EscBatteryPluginPrivate
{
  /// \brief Subscribe to every <_elemName> topic in _sdf; any message on
  /// them sets startDraining to _value.
  public: void SubscribeDrainingTopics(
      const std::shared_ptr<const sdf::Element> &_sdf,
      const std::string &_elemName, bool _value);

  /// \brief Charger connected/disconnected (service or topic).
  public: void OnEnableRecharge(const gz::msgs::Boolean &);
  public: void OnDisableRecharge(const gz::msgs::Boolean &);

  /// \brief External power demand [W] (gz.msgs.Double).
  public: void OnPowerLoad(const gz::msgs::Double &_msg);

  public: std::string modelName;
  public: std::string batteryName;
  public: gz::common::BatteryPtr battery;
  public: int32_t consumerId{-1};
  public: gz::sim::Entity batteryEntity{gz::sim::kNullEntity};
  public: gz::sim::Model model{gz::sim::kNullEntity};

  /// \brief Cells, charger and cutoff around the validated EscModel.
  public: BatteryPack pack;

  // Load bookkeeping (same role as in LinearBatteryPlugin).
  public: double tau{1.0};
  public: double iraw{0.0};
  public: double ismooth{0.0};
  public: double initialPowerLoad{0.0};

  // Set from transport callbacks, read in the simulation thread.
  public: std::atomic<bool> startDraining{false};
  public: std::atomic<bool> startCharging{false};
  public: std::atomic<double> topicPowerLoad{0.0};

  public: bool rechargeEnabled{false};
  public: bool invertCurrentSign{false};
  public: bool depletedPrinted{false};

  public: std::chrono::steady_clock::duration stepSize{0};
  public: gz::transport::Node node;
  public: gz::transport::Node::Publisher statePub;
};
}  // namespace gz_ecm_battery_plugin

/////////////////////////////////////////////////
void EscBatteryPluginPrivate::SubscribeDrainingTopics(
    const std::shared_ptr<const sdf::Element> &_sdf,
    const std::string &_elemName, bool _value)
{
  sdf::ElementConstPtr elem = _sdf->FindElement(_elemName);
  while (elem)
  {
    const std::string topic = elem->Get<std::string>();
    std::function<void(const char *, const size_t,
        const gz::transport::MessageInfo &)> cb =
        [this, _value](const char *, const size_t,
                       const gz::transport::MessageInfo &)
        {
          this->startDraining = _value;
        };
    if (this->node.SubscribeRaw(topic, cb))
    {
      gzmsg << "EscBatteryPlugin: any message on [" << topic << "] "
            << (_value ? "starts" : "stops") << " draining.\n";
    }
    else
    {
      gzerr << "EscBatteryPlugin: could not subscribe to [" << topic << "]\n";
    }
    elem = elem->GetNextElement(_elemName);
  }
}

/////////////////////////////////////////////////
void EscBatteryPluginPrivate::OnEnableRecharge(const gz::msgs::Boolean &)
{
  this->startCharging = true;
}

/////////////////////////////////////////////////
void EscBatteryPluginPrivate::OnDisableRecharge(const gz::msgs::Boolean &)
{
  this->startCharging = false;
}

/////////////////////////////////////////////////
void EscBatteryPluginPrivate::OnPowerLoad(const gz::msgs::Double &_msg)
{
  const double watts = std::max(_msg.data(), 0.0);
  this->topicPowerLoad = watts;
  if (watts > 0.0)
    this->startDraining = true;
}

/////////////////////////////////////////////////
EscBatteryPlugin::EscBatteryPlugin()
    : dataPtr(std::make_unique<EscBatteryPluginPrivate>())
{
}

/////////////////////////////////////////////////
EscBatteryPlugin::~EscBatteryPlugin()
{
  if (this->dataPtr->battery)
  {
    if (this->dataPtr->consumerId != -1)
      this->dataPtr->battery->RemoveConsumer(this->dataPtr->consumerId);
    this->dataPtr->battery->ResetUpdateFunc();
  }
}

/////////////////////////////////////////////////
void EscBatteryPlugin::Configure(const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager & /*_eventMgr*/)
{
  auto model = gz::sim::Model(_entity);
  if (!model.Valid(_ecm))
  {
    gzerr << "EscBatteryPlugin must be attached to a model entity. "
          << "Failed to initialize." << std::endl;
    return;
  }
  this->dataPtr->model = model;
  this->dataPtr->modelName = model.Name(_ecm);

  // --- Cell parameters ----------------------------------------------------
  // <capacity> and every ECM parameter below describe ONE CELL. With the
  // default 1 series x 1 parallel the "cell" is the whole battery, which is
  // how every world written for versions before 1.4.0 is read.
  if (!_sdf->HasElement("capacity"))
  {
    gzerr << "EscBatteryPlugin: <capacity> (Ah) is required.\n";
    return;
  }
  EscModelParams escParams;
  escParams.capacityAh = _sdf->Get<double>("capacity");
  if (escParams.capacityAh <= 0)
  {
    gzerr << "EscBatteryPlugin: <capacity> must be > 0.\n";
    return;
  }
  escParams.r0 = _sdf->Get<double>("r0", 0.05).first;
  escParams.r1 = _sdf->Get<double>("r1", 0.0).first;
  escParams.c1 = _sdf->Get<double>("c1", 1.0).first;
  if (escParams.c1 <= 0)
  {
    gzerr << "EscBatteryPlugin: <c1> must be > 0. Using 1.0.\n";
    escParams.c1 = 1.0;
  }
  // Optional second RC branch (<r2> absent or <= 0 disables it). See
  // EscModel.hh for when it helps.
  escParams.r2 = _sdf->Get<double>("r2", 0.0).first;
  escParams.c2 = _sdf->Get<double>("c2", 1.0).first;
  if (escParams.c2 <= 0)
  {
    gzerr << "EscBatteryPlugin: <c2> must be > 0. Using 1.0.\n";
    escParams.c2 = 1.0;
  }
  escParams.hystM = _sdf->Get<double>("hysteresis_m", 0.0).first;
  escParams.hystM0 = _sdf->Get<double>("hysteresis_m0", 0.0).first;
  escParams.hystGamma = _sdf->Get<double>("hysteresis_gamma", 50.0).first;
  escParams.coulombicEff = _sdf->Get<double>("coulombic_efficiency", 1.0).first;
  if (escParams.coulombicEff <= 0.0 || escParams.coulombicEff > 1.0)
  {
    gzerr << "EscBatteryPlugin: <coulombic_efficiency> must be in (0, 1]. "
          << "Using 1.0.\n";
    escParams.coulombicEff = 1.0;
  }

  // OCV(SOC) curve: one or more <ocv_point soc="..." voltage="..."/>.
  std::vector<double> socPts;
  std::vector<double> ocvPts;
  sdf::ElementConstPtr ocvElem = _sdf->FindElement("ocv_point");
  while (ocvElem)
  {
    socPts.push_back(ocvElem->Get<double>("soc"));
    ocvPts.push_back(ocvElem->Get<double>("voltage"));
    ocvElem = ocvElem->GetNextElement("ocv_point");
  }
  if (socPts.size() < 2)
  {
    gzerr << "EscBatteryPlugin: need at least 2 <ocv_point> elements "
          << "(got " << socPts.size() << "). Failed to initialize.\n";
    return;
  }
  for (std::size_t i = 1; i < socPts.size(); ++i)
  {
    if (socPts[i] <= socPts[i - 1])
    {
      gzerr << "EscBatteryPlugin: <ocv_point> soc values must be strictly "
            << "increasing.\n";
      return;
    }
  }
  CubicSpline ocvSpline;
  ocvSpline.Build(socPts, ocvPts);

  // --- Pack, charger and cutoff -------------------------------------------
  PackParams packParams;
  packParams.seriesCells = _sdf->Get<int>("series_cells", 1).first;
  packParams.parallelCells = _sdf->Get<int>("parallel_cells", 1).first;
  if (packParams.seriesCells < 1 || packParams.parallelCells < 1)
  {
    gzerr << "EscBatteryPlugin: <series_cells> and <parallel_cells> must be "
          << ">= 1. Failed to initialize.\n";
    return;
  }
  const double ns = packParams.seriesCells;
  const double np = packParams.parallelCells;
  const double packCapacityAh = escParams.capacityAh * np;
  packParams.cutoffVoltage = _sdf->Get<double>("cutoff_voltage", 0.0).first;

  // Recharge, with the LinearBatteryPlugin interface: <enable_recharge> and
  // <charging_time> [h] give a constant current of capacity / charging_time.
  // <charge_current> [A] sets that current directly, and the optional
  // <charge_voltage_limit> [V] adds a constant-voltage phase.
  this->dataPtr->rechargeEnabled =
      _sdf->Get<bool>("enable_recharge", false).first;
  if (this->dataPtr->rechargeEnabled)
  {
    if (_sdf->HasElement("charge_current"))
    {
      packParams.chargeCurrent = _sdf->Get<double>("charge_current");
    }
    else if (_sdf->HasElement("charging_time"))
    {
      const double hours = _sdf->Get<double>("charging_time");
      if (hours > 0.0)
        packParams.chargeCurrent = packCapacityAh / hours;
    }
    if (packParams.chargeCurrent <= 0.0)
    {
      gzerr << "EscBatteryPlugin: <enable_recharge> needs a positive "
            << "<charge_current> [A] or <charging_time> [h]. Recharge "
            << "disabled.\n";
      this->dataPtr->rechargeEnabled = false;
    }
    packParams.chargeVoltageLimit =
        _sdf->Get<double>("charge_voltage_limit", 0.0).first;
    packParams.chargeTerminationCurrent =
        _sdf->Get<double>("charge_termination_current", 0.0).first;
  }

  // --- Parameterization sanity checks -------------------------------------
  //
  // An equivalent-circuit model can only reproduce the end-of-discharge
  // voltage collapse if its OCV curve actually reaches down to a depleted
  // state. If the lowest OCV point sits well above the voltage the cell
  // really reaches, the model is *structurally* unable to predict that
  // collapse, no matter how well R0/R1/C1 are fitted -- and end of discharge
  // is precisely where low-voltage failsafes and return-to-home decisions are
  // made. This was measured: an OCV curve whose floor sat 733 mV above the
  // measured minimum made the modelled failsafe fire hours late, while a
  // curve reaching within 362 mV of it fired within a minute of the real
  // cell. See the paper and validation_data/validate_ocv_provenance.py.
  //
  // These are warnings, not errors: the user may legitimately be simulating
  // only a partial discharge, or a chemistry with a different cutoff.
  {
    const double socFloor = socPts.front();
    const double ocvFloor = ocvPts.front() * ns;

    if (socFloor > 0.02)
    {
      gzwarn << "EscBatteryPlugin: the OCV curve starts at SOC=" << socFloor
             << ", so everything below that is flat-extrapolated. Real cells "
             << "drop steeply near 0% SOC; end-of-discharge behaviour will be "
             << "optimistic. Add <ocv_point> entries down to SOC=0.\n";
    }

    // Largest ohmic drop this configuration can produce at the configured
    // load, i.e. the deepest terminal voltage the model can reach.
    const double rCell = escParams.r0
        + (escParams.r1 > 0.0 ? escParams.r1 : 0.0)
        + (escParams.r2 > 0.0 ? escParams.r2 : 0.0);
    const double rPack = rCell * ns / np;
    double iMax = 0.0;
    if (_sdf->HasElement("power_load") && ocvFloor > 0.0)
      iMax = _sdf->Get<double>("power_load") / ocvFloor;
    const double vFloorReachable = ocvFloor - iMax * rPack;

    gzmsg << "EscBatteryPlugin: OCV curve spans SOC ["
          << socFloor << ", " << socPts.back() << "], voltage ["
          << ocvFloor << ", " << ocvPts.back() * ns << "] V. Deepest terminal "
          << "voltage this configuration can reach is about "
          << vFloorReachable << " V (OCV floor minus " << iMax * rPack
          << " V of ohmic drop at the configured load). Compare that against "
          << "your cell's datasheet cutoff: if the cutoff is lower, the model "
          << "cannot reproduce the final part of the discharge.\n";
    if (packParams.cutoffVoltage > 0.0 &&
        packParams.cutoffVoltage < vFloorReachable)
    {
      gzwarn << "EscBatteryPlugin: <cutoff_voltage> " << packParams.cutoffVoltage
             << " V is below the deepest voltage the model can reach at the "
             << "configured <power_load>; the cutoff can only trigger under "
             << "heavier loads.\n";
    }
  }
  // ------------------------------------------------------------------------

  this->dataPtr->pack.Configure(escParams, ocvSpline, packParams);

  // Optional: R0(SOC) / R1(SOC) curves, same repeated-element pattern as
  // <ocv_point>. Real cells are more resistive near SOC extremes; if these
  // are absent, the plugin keeps using the constant <r0>/<r1>.
  auto buildOptionalCurve = [&](const char *_elemName,
      std::function<void(CubicSpline)> _setter)
  {
    std::vector<double> xs, ys;
    sdf::ElementConstPtr elem = _sdf->FindElement(_elemName);
    while (elem)
    {
      xs.push_back(elem->Get<double>("soc"));
      ys.push_back(elem->Get<double>("ohm"));
      elem = elem->GetNextElement(_elemName);
    }
    if (xs.size() >= 2)
    {
      CubicSpline spline;
      spline.Build(xs, ys);
      _setter(std::move(spline));
      gzmsg << "EscBatteryPlugin: using SOC-dependent " << _elemName
            << " (" << xs.size() << " points).\n";
    }
    else if (xs.size() == 1)
    {
      gzwarn << "EscBatteryPlugin: need >= 2 <" << _elemName
             << "> to build a curve, got 1. Ignoring, using constant.\n";
    }
  };
  buildOptionalCurve("r0_point", [this](CubicSpline s)
      { this->dataPtr->pack.Cell().SetR0Curve(std::move(s)); });
  buildOptionalCurve("r1_point", [this](CubicSpline s)
      { this->dataPtr->pack.Cell().SetR1Curve(std::move(s)); });

  // <initial_charge> is the charge of the whole battery [Ah].
  double z0 = 1.0;
  if (_sdf->HasElement("initial_charge"))
  {
    const double q0 = _sdf->Get<double>("initial_charge");
    z0 = std::clamp(q0 / packCapacityAh, 0.0, 1.0);
  }
  this->dataPtr->pack.Reset(z0);

  double initVoltage = this->dataPtr->pack.RestVoltage();
  if (_sdf->HasElement("voltage"))
    initVoltage = _sdf->Get<double>("voltage");

  if (!_sdf->HasElement("battery_name"))
  {
    gzerr << "EscBatteryPlugin: <battery_name> is required.\n";
    return;
  }
  this->dataPtr->batteryName = _sdf->Get<std::string>("battery_name");
  this->dataPtr->tau = _sdf->Get<double>("smooth_current_tau", 1.0).first;
  if (this->dataPtr->tau <= 0)
    this->dataPtr->tau = 1.0;
  this->dataPtr->invertCurrentSign =
      _sdf->Get<bool>("invert_current_sign", false).first;

  this->dataPtr->batteryEntity = _ecm.CreateEntity();
  _ecm.CreateComponent(this->dataPtr->batteryEntity,
      gz::sim::components::Name(this->dataPtr->batteryName));
  _ecm.SetParentEntity(this->dataPtr->batteryEntity, _entity);

  this->dataPtr->battery = std::make_shared<gz::common::Battery>(
      this->dataPtr->batteryName, initVoltage);
  this->dataPtr->battery->Init();
  this->dataPtr->battery->SetUpdateFunc(
      std::bind(&EscBatteryPlugin::OnUpdateVoltage, this,
          std::placeholders::_1));

  // The consumer is always registered: PreUpdate() adds the BatteryPowerLoad
  // components of other systems and the power-load topic to it, so without a
  // consumer those loads would be ignored and the battery would never drain.
  if (_sdf->HasElement("power_load"))
    this->dataPtr->initialPowerLoad = _sdf->Get<double>("power_load");
  else
    gzmsg << "EscBatteryPlugin: no <power_load> specified; the battery is "
          << "drained only by the power-load topic and by the "
          << "BatteryPowerLoad components of other systems.\n";
  this->dataPtr->consumerId = this->dataPtr->battery->AddConsumer();
  if (!this->dataPtr->battery->SetPowerLoad(
          this->dataPtr->consumerId, this->dataPtr->initialPowerLoad))
    gzerr << "EscBatteryPlugin: failed to set initial power load.\n";

  this->dataPtr->startDraining =
      _sdf->Get<bool>("start_draining", false).first;

  _ecm.CreateComponent(this->dataPtr->batteryEntity,
      gz::sim::components::BatterySoC(z0));

  const std::string prefix{"/model/" + this->dataPtr->modelName +
      "/battery/" + this->dataPtr->batteryName};

  // Draining topics (LinearBatteryPlugin interface).
  this->dataPtr->SubscribeDrainingTopics(_sdf, "power_draining_topic", true);
  this->dataPtr->SubscribeDrainingTopics(
      _sdf, "stop_power_draining_topic", false);

  // Power-load topic: gz.msgs.Double in W, added to <power_load> and to the
  // BatteryPowerLoad components. A positive value also starts draining.
  {
    std::string loadTopic = prefix + "/power_load";
    if (_sdf->HasElement("power_load_topic"))
      loadTopic = _sdf->Get<std::string>("power_load_topic");
    const auto validLoadTopic =
        gz::transport::TopicUtils::AsValidTopic(loadTopic);
    if (validLoadTopic.empty() ||
        !this->dataPtr->node.Subscribe(validLoadTopic,
            &EscBatteryPluginPrivate::OnPowerLoad, this->dataPtr.get()))
    {
      gzerr << "EscBatteryPlugin: could not subscribe to power-load topic ["
            << loadTopic << "]\n";
    }
    else
    {
      gzmsg << "EscBatteryPlugin: power load [W] read from ["
            << validLoadTopic << "]\n";
    }
  }

  // Recharge services and topics (LinearBatteryPlugin interface).
  if (this->dataPtr->rechargeEnabled)
  {
    const auto startTopic =
        gz::transport::TopicUtils::AsValidTopic(prefix + "/recharge/start");
    const auto stopTopic =
        gz::transport::TopicUtils::AsValidTopic(prefix + "/recharge/stop");
    if (startTopic.empty() || stopTopic.empty())
    {
      gzerr << "EscBatteryPlugin: invalid recharge topics under [" << prefix
            << "]. Recharge disabled.\n";
      this->dataPtr->rechargeEnabled = false;
    }
    else
    {
      this->dataPtr->node.Advertise(startTopic,
          &EscBatteryPluginPrivate::OnEnableRecharge, this->dataPtr.get());
      this->dataPtr->node.Advertise(stopTopic,
          &EscBatteryPluginPrivate::OnDisableRecharge, this->dataPtr.get());
      if (_sdf->Get<bool>("recharge_by_topic", false).first)
      {
        this->dataPtr->node.Subscribe(startTopic,
            &EscBatteryPluginPrivate::OnEnableRecharge, this->dataPtr.get());
        this->dataPtr->node.Subscribe(stopTopic,
            &EscBatteryPluginPrivate::OnDisableRecharge, this->dataPtr.get());
      }
      std::ostringstream text;
      text << "EscBatteryPlugin: recharge at " << packParams.chargeCurrent;
      if (packParams.chargeVoltageLimit > 0.0)
        text << " A up to " << packParams.chargeVoltageLimit << " V (CC-CV)";
      else
        text << " A (constant current)";
      text << "; start/stop on [" << startTopic << "], [" << stopTopic << "]";
      gzmsg << text.str() << std::endl;
    }
  }

  const std::string stateTopic{prefix + "/state"};
  auto validTopic = gz::transport::TopicUtils::AsValidTopic(stateTopic);
  if (validTopic.empty())
  {
    gzerr << "EscBatteryPlugin: invalid state topic [" << stateTopic
          << "]\n";
    return;
  }
  gz::transport::AdvertiseMessageOptions opts;
  opts.SetMsgsPerSec(50);
  this->dataPtr->statePub =
      this->dataPtr->node.Advertise<gz::msgs::BatteryState>(validTopic, opts);

  gzmsg << "EscBatteryPlugin configured. Battery [" << this->dataPtr->batteryName
        << "] on model [" << this->dataPtr->modelName << "], capacity "
        << packCapacityAh << " Ah, R0=" << escParams.r0
        << " Ohm, R1=" << escParams.r1 << " Ohm, C1="
        << escParams.c1 << " F, R2=" << escParams.r2 << " Ohm, C2="
        << escParams.c2 << " F, " << packParams.seriesCells << "S"
        << packParams.parallelCells << "P, publishing on [" << stateTopic
        << "]" << std::endl;
}

/////////////////////////////////////////////////
void EscBatteryPlugin::PreUpdate(const gz::sim::UpdateInfo & /*_info*/,
    gz::sim::EntityComponentManager &_ecm)
{
  if (!this->dataPtr->battery)
    return;

  double totalPowerLoad =
      this->dataPtr->initialPowerLoad + this->dataPtr->topicPowerLoad;
  _ecm.Each<gz::sim::components::BatteryPowerLoad>(
      [&](const gz::sim::Entity &,
          const gz::sim::components::BatteryPowerLoad *_load) -> bool
      {
        if (_load->Data().batteryId == this->dataPtr->batteryEntity)
          totalPowerLoad += _load->Data().batteryPowerLoad;
        return true;
      });

  if (!this->dataPtr->battery->SetPowerLoad(
          this->dataPtr->consumerId, totalPowerLoad))
    gzerr << "EscBatteryPlugin: failed to set consumer power load.\n";

  // As in LinearBatteryPlugin: if draining has not started, start it as soon
  // as any joint of the model is commanded to move.
  if (this->dataPtr->startDraining)
    return;
  const auto joints = _ecm.ChildrenByComponents(
      this->dataPtr->model.Entity(), gz::sim::components::Joint());
  for (const gz::sim::Entity joint : joints)
  {
    const auto *vel =
        _ecm.Component<gz::sim::components::JointVelocityCmd>(joint);
    if (vel)
    {
      for (double v : vel->Data())
      {
        if (std::abs(v) > 0.0)
        {
          this->dataPtr->startDraining = true;
          return;
        }
      }
    }
    const auto *force =
        _ecm.Component<gz::sim::components::JointForceCmd>(joint);
    if (force)
    {
      for (double f : force->Data())
      {
        if (std::abs(f) > 0.0)
        {
          this->dataPtr->startDraining = true;
          return;
        }
      }
    }
  }
}

/////////////////////////////////////////////////
void EscBatteryPlugin::Update(const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm)
{
  if (!this->dataPtr->battery || _info.paused)
    return;

  if (_info.dt < std::chrono::steady_clock::duration::zero())
  {
    gzwarn << "EscBatteryPlugin: detected jump back in time; the battery "
           << "state is not rewound.\n";
  }

  this->dataPtr->stepSize = _info.dt;
  this->dataPtr->battery->Update();

  // BatterySoC is what gz-sim's Physics, Sensors and Thruster systems read:
  // at <= 0 they stop the model's joints, sensors and thrusters. A pack that
  // has crossed <cutoff_voltage> is reported as 0 for that reason, while the
  // BatteryState message keeps the true state of charge.
  const auto &pack = this->dataPtr->pack;
  auto *soc = _ecm.Component<gz::sim::components::BatterySoC>(
      this->dataPtr->batteryEntity);
  if (soc)
    soc->Data() = pack.Depleted() ? 0.0 : pack.StateOfCharge();

  if (pack.Depleted() && !this->dataPtr->depletedPrinted)
  {
    if (pack.CutOff())
    {
      gzwarn << "Model " << this->dataPtr->modelName << ": battery ["
             << this->dataPtr->batteryName << "] cut off at "
             << this->dataPtr->battery->Voltage() << " V (state of charge "
             << pack.StateOfCharge() << ").\n";
    }
    else
    {
      gzwarn << "Model " << this->dataPtr->modelName << " out of battery.\n";
    }
    this->dataPtr->depletedPrinted = true;
  }
  else if (!pack.Depleted())
  {
    this->dataPtr->depletedPrinted = false;
  }
}

/////////////////////////////////////////////////
void EscBatteryPlugin::PostUpdate(const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager & /*_ecm*/)
{
  if (_info.paused || !this->dataPtr->statePub || !this->dataPtr->battery)
    return;

  const auto &pack = this->dataPtr->pack;
  gz::msgs::BatteryState msg;
  msg.mutable_header()->mutable_stamp()->CopyFrom(
      gz::sim::convert<gz::msgs::Time>(_info.simTime));
  msg.set_voltage(this->dataPtr->battery->Voltage());
  const double current = pack.Current();
  msg.set_current(this->dataPtr->invertCurrentSign ? -current : current);
  msg.set_charge(pack.StateOfCharge() * pack.CapacityAh());
  msg.set_capacity(pack.CapacityAh());
  msg.set_percentage(pack.StateOfCharge());

  const bool charging =
      this->dataPtr->rechargeEnabled && this->dataPtr->startCharging;
  if (charging)
  {
    msg.set_power_supply_status(pack.ChargeComplete()
        ? gz::msgs::BatteryState::FULL
        : gz::msgs::BatteryState::CHARGING);
  }
  else if (this->dataPtr->startDraining)
  {
    msg.set_power_supply_status(gz::msgs::BatteryState::DISCHARGING);
  }
  else
  {
    msg.set_power_supply_status(gz::msgs::BatteryState::NOT_CHARGING);
  }
  this->dataPtr->statePub.Publish(msg);
}

/////////////////////////////////////////////////
double EscBatteryPlugin::OnUpdateVoltage(const gz::common::Battery *_battery)
{
  const double dt = std::chrono::duration_cast<std::chrono::nanoseconds>(
      this->dataPtr->stepSize).count() * 1e-9;
  if (dt <= 0.0)
    return _battery->Voltage();

  // Convert the summed power load [W] into a discharge current [A] --
  // same convention as LinearBatteryPlugin (positive = discharging).
  double totalPower = 0.0;
  if (this->dataPtr->startDraining)
  {
    for (const auto &load : _battery->PowerLoads())
      totalPower += load.second;
  }
  this->dataPtr->iraw = totalPower / std::max(_battery->Voltage(), 1e-3);

  const double k = std::min(dt / this->dataPtr->tau, 1.0);
  this->dataPtr->ismooth += k * (this->dataPtr->iraw - this->dataPtr->ismooth);

  const bool charging =
      this->dataPtr->rechargeEnabled && this->dataPtr->startCharging;

  // Same EscModel class validated standalone against real measured cell
  // data in validation_data/ -- not a parallel reimplementation.
  return this->dataPtr->pack.Step(this->dataPtr->ismooth, charging, dt);
}

GZ_ADD_PLUGIN(EscBatteryPlugin, gz::sim::System,
    EscBatteryPlugin::ISystemConfigure,
    EscBatteryPlugin::ISystemPreUpdate,
    EscBatteryPlugin::ISystemUpdate,
    EscBatteryPlugin::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(EscBatteryPlugin,
    "gz_ecm_battery_plugin::EscBatteryPlugin")
