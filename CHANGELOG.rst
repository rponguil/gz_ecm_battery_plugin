^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package gz_ecm_battery_plugin
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.4.0 (2026-12-04)
------------------
* Series/parallel packs (``<series_cells>``, ``<parallel_cells>``) of identical cells.
* CC-CV charger: ``<charge_current>`` or ``<charging_time>``, ``<charge_voltage_limit>``,
  ``<charge_termination_current>``; recharge services, or topics with ``<recharge_by_topic>``.
* Low-voltage cutoff (``<cutoff_voltage>``), held until a charger is connected.
* Power-load topic (``gz.msgs.Double``, W; ``<power_load_topic>`` to rename it).
* ``LinearBatteryPlugin`` parity: draining topics, draining starts when a joint is commanded,
  ``<invert_current_sign>``, ``BatteryState`` status and header stamp.
* Fix: the coulombic efficiency is applied on charge, not on discharge.
* Fix: the battery consumer is registered without ``<power_load>``, so ``BatteryPowerLoad``
  components of other systems drain the battery.
* Fix: the C/20 pseudo-OCV curve in ``validation_data/`` is deterministic, continuous and
  monotonic; the NCR18650PF OCV points of the 6S3P example world follow it.
* Installation: ``gz_*_vendor`` dependencies resolvable by rosdep, environment hook that adds
  the plugin to ``GZ_SIM_SYSTEM_PLUGIN_PATH``, builds against Gazebo Harmonic, Ionic and Jetty.
* README, section "Changes in v1.4.0", gives the details and the affected numbers.

1.3.0 (2026-09-22)
------------------
* Validation on dynamic loads not used for fitting; measured cost per simulation step.

1.2.1 (2026-09-05)
------------------
* Complete SDF parameter reference.

1.2.0 (2026-09-05)
------------------
* Runnable comparison against ``LinearBatteryPlugin``; every reported number recorded where it
  is computed; CI and Docker documented.

1.1.0 (2026-09-05)
------------------
* CI, pinned Docker environment and end-to-end test; OCV-provenance figure script.

1.0.0 (2026-09-04)
------------------
* First release: equivalent-circuit (ESC) battery model for Gazebo Sim with up to two RC
  branches and hysteresis, and its validation against measured cell data.
