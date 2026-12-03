#!/usr/bin/env python3
"""Integration tests of the plugin features inside Gazebo Sim.

Each scenario writes a small world, runs `gz sim` headless, records the
BatteryState topic with `gz topic -e`, and checks the behaviour:

  load_topic     no <power_load>; a gz.msgs.Double on the power-load topic
                 drains the battery and starts draining
  start_motion   no <start_draining>; a joint commanded to move starts it
  pack           4S2P: pack voltage and capacity
  recharge       CC-CV recharge started by topic: voltage never exceeds the
                 limit, charge rises, status CHARGING then FULL
  cutoff         a pack crossing <cutoff_voltage> is cut off: current drops
                 to zero while the state of charge stays above zero

Only the `gz` command-line tools are used, so the test runs unchanged on
Harmonic, Ionic and Jetty.

Run:  python3 test/test_features.py [scenario ...]
Requires: gz sim on PATH and GZ_SIM_SYSTEM_PLUGIN_PATH pointing at the build.
"""

import os
import re
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

OCV = [(0.0, 3.00), (0.05, 3.30), (0.10, 3.45), (0.20, 3.55), (0.30, 3.62),
       (0.40, 3.68), (0.50, 3.72), (0.60, 3.78), (0.70, 3.85), (0.80, 3.94),
       (0.90, 4.05), (1.00, 4.20)]


def world(plugin_extra, model_extra="", world_extra=""):
    ocv = "\n".join(f'        <ocv_point soc="{s}" voltage="{v}"/>'
                    for s, v in OCV)
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="feature_test">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    {world_extra}
    <model name="robot">
      <link name="base">
        <inertial><mass>1</mass></inertial>
      </link>
      {model_extra}
      <plugin filename="gz_ecm_battery_plugin"
              name="gz_ecm_battery_plugin::EscBatteryPlugin">
        <battery_name>bat</battery_name>
        <capacity>2.5</capacity>
        <r0>0.05</r0>
        <r1>0.02</r1>
        <c1>400</c1>
        <smooth_current_tau>0.01</smooth_current_tau>
{ocv}
{plugin_extra}
      </plugin>
    </model>
  </world>
</sdf>
"""


STATE = "/model/robot/battery/bat/state"


class Run:
    """Run one world headless and record the battery state."""

    def __init__(self, sdf_text, iterations, partition):
        self.env = dict(os.environ, GZ_IP="127.0.0.1", GZ_PARTITION=partition)
        build = os.path.join(ROOT, "build")
        path = self.env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
        if build not in path:
            self.env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = f"{path}:{build}" if path else build
        self.tmp = tempfile.mkdtemp(prefix="ecm_feat_")
        self.world = os.path.join(self.tmp, "world.sdf")
        with open(self.world, "w") as f:
            f.write(sdf_text)
        self.iterations = iterations
        self.msgs = []
        self.log = ""

    def _reader(self, proc):
        block = []
        for line in proc.stdout:
            if line.strip() == "" and block:
                self.msgs.append(parse("".join(block)))
                block = []
            else:
                block.append(line)

    def start(self):
        self.echo = subprocess.Popen(
            ["gz", "topic", "-e", "-t", STATE], env=self.env,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        threading.Thread(target=self._reader, args=(self.echo,),
                         daemon=True).start()
        time.sleep(1.0)
        self.sim = subprocess.Popen(
            ["gz", "sim", "-s", "-r", "-v", "4", "--iterations",
             str(self.iterations), self.world], env=self.env,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        return self

    def wait_for_state(self, timeout=60):
        """Block until the first BatteryState arrives (server is running)."""
        t0 = time.time()
        while not self.msgs and time.time() - t0 < timeout:
            time.sleep(0.1)
        return bool(self.msgs)

    def publish(self, topic, msg_type, payload):
        subprocess.run(["gz", "topic", "-t", topic, "-m", msg_type,
                        "-p", payload], env=self.env, timeout=30,
                       capture_output=True)

    def wait(self, timeout=600):
        out, _ = self.sim.communicate(timeout=timeout)
        self.log = re.sub(r"\x1b\[[0-9;]*m", "", out)
        time.sleep(1.0)
        self.echo.terminate()
        return self


def parse(text):
    # Protobuf text output omits fields equal to zero.
    m = {}
    for key in ("voltage", "current", "charge", "capacity", "percentage"):
        r = re.search(rf"^{key}: ([-\d.eE+]+)", text, re.M)
        m[key] = float(r.group(1)) if r else 0.0
    r = re.search(r"^power_supply_status: (\w+)", text, re.M)
    m["status"] = r.group(1) if r else "UNKNOWN"
    sec = re.search(r"sec: (\d+)", text)
    nsec = re.search(r"nsec: (\d+)", text)
    m["t"] = (int(sec.group(1)) if sec else 0) + \
        (int(nsec.group(1)) * 1e-9 if nsec else 0.0)
    return m


def check(name, cond, detail=""):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}"
          + (f"  ({detail})" if detail else ""))
    return cond


def has_stamp(msgs):
    return any(m["t"] > 0 for m in msgs)


# ------------------------------------------------------------------ scenarios

def scenario_load_topic():
    r = Run(world("        <start_draining>false</start_draining>"),
            1000000, "feat_load").start()
    topic = "/model/robot/battery/bat/power_load"
    r.wait_for_state()
    for _ in range(5):
        r.publish(topic, "gz.msgs.Double", "data: 20")
        time.sleep(0.5)
    r.wait()
    ms = r.msgs
    ok = check("messages received", len(ms) > 10, f"n={len(ms)}")
    if not ok:
        return False
    drop = ms[0]["percentage"] - ms[-1]["percentage"]
    ok &= check("state of charge drops", drop > 1e-4, f"drop={drop:.2e}")
    ok &= check("status DISCHARGING",
                ms[-1]["status"] == "DISCHARGING", ms[-1]["status"])
    ok &= check("current ~ 20 W / V", abs(ms[-1]["current"] -
                20.0 / ms[-1]["voltage"]) < 0.05,
                f"I={ms[-1]['current']:.3f} A")
    ok &= check("header stamp set", has_stamp(ms))
    ok &= check("no errors", "[Err]" not in r.log)
    return ok


def scenario_start_motion():
    joint = """
      <link name="wheel"><pose>0 0 0.1 0 0 0</pose>
        <inertial><mass>0.1</mass></inertial></link>
      <joint name="axle" type="revolute">
        <parent>base</parent><child>wheel</child>
        <axis><xyz>0 1 0</xyz></axis>
      </joint>
      <plugin filename="gz-sim-joint-controller-system"
              name="gz::sim::systems::JointController">
        <joint_name>axle</joint_name>
        <initial_velocity>1.0</initial_velocity>
      </plugin>"""
    r = Run(world("        <power_load>10</power_load>", model_extra=joint),
            20000, "feat_motion").start().wait()
    ms = r.msgs
    ok = check("messages received", len(ms) > 5, f"n={len(ms)}")
    if not ok:
        return False
    ok &= check("draining started by motion",
                ms[-1]["status"] == "DISCHARGING", ms[-1]["status"])
    ok &= check("state of charge drops",
                ms[-1]["percentage"] < ms[0]["percentage"])
    return ok


def scenario_pack():
    r = Run(world("""        <series_cells>4</series_cells>
        <parallel_cells>2</parallel_cells>
        <power_load>40</power_load>
        <start_draining>true</start_draining>"""),
            5000, "feat_pack").start().wait()
    ms = r.msgs
    ok = check("messages received", len(ms) > 3, f"n={len(ms)}")
    if not ok:
        return False
    ok &= check("capacity 2 x 2.5 Ah", abs(ms[0]["capacity"] - 5.0) < 1e-9,
                f"{ms[0]['capacity']}")
    v = ms[-1]["voltage"]
    ok &= check("pack voltage ~ 4 x cell (16-16.8 V)", 15.5 < v < 16.85,
                f"V={v:.3f}")
    ok &= check("configure log reports 4S2P", "4S2P" in r.log)
    return ok


def scenario_recharge():
    vlim = 4.15
    r = Run(world(f"""        <initial_charge>1.25</initial_charge>
        <enable_recharge>true</enable_recharge>
        <recharge_by_topic>true</recharge_by_topic>
        <charge_current>5</charge_current>
        <charge_voltage_limit>{vlim}</charge_voltage_limit>
        <charge_termination_current>2.0</charge_termination_current>"""),
            1000000, "feat_recharge").start()
    r.wait_for_state()
    for _ in range(5):
        r.publish("/model/robot/battery/bat/recharge/start",
                  "gz.msgs.Boolean", "data: true")
        time.sleep(0.5)
    r.wait()
    ms = r.msgs
    ok = check("messages received", len(ms) > 10, f"n={len(ms)}")
    if not ok:
        return False
    statuses = {m["status"] for m in ms}
    ok &= check("status CHARGING seen", "CHARGING" in statuses,
                str(sorted(statuses)))
    ok &= check("status FULL at the end", ms[-1]["status"] == "FULL",
                f"{ms[-1]['status']}, I={ms[-1]['current']:.3f} A")
    vmax = max(m["voltage"] for m in ms)
    ok &= check("voltage never above the limit", vmax <= vlim + 1e-6,
                f"Vmax={vmax:.4f}")
    ok &= check("charge rises", ms[-1]["percentage"] > ms[0]["percentage"] + 0.2,
                f"{ms[0]['percentage']:.4f} -> {ms[-1]['percentage']:.4f}")
    ok &= check("constant-current phase at -5 A",
                min(m["current"] for m in ms) < -4.99,
                f"Imin={min(m['current'] for m in ms):.3f}")
    cv = [m for m in ms if m["status"] == "CHARGING" and m["current"] > -4.9]
    ok &= check("constant-voltage phase tapers the current", len(cv) > 3)
    return ok


def scenario_cutoff():
    r = Run(world("""        <series_cells>3</series_cells>
        <initial_charge>0.35</initial_charge>
        <cutoff_voltage>10.2</cutoff_voltage>
        <power_load>120</power_load>
        <start_draining>true</start_draining>"""),
            60000, "feat_cutoff").start().wait()
    ms = r.msgs
    ok = check("messages received", len(ms) > 10, f"n={len(ms)}")
    if not ok:
        return False
    ok &= check("cutoff reported in the log", "cut off at" in r.log)
    last = ms[-1]
    ok &= check("current zero after cutoff", abs(last["current"]) < 1e-6,
                f"I={last['current']}")
    ok &= check("state of charge still above zero", last["percentage"] > 0,
                f"z={last['percentage']:.4f}")
    ok &= check("voltage recovers above cutoff", last["voltage"] > 10.2,
                f"V={last['voltage']:.3f}")
    return ok


SCENARIOS = {
    "load_topic": scenario_load_topic,
    "start_motion": scenario_start_motion,
    "pack": scenario_pack,
    "recharge": scenario_recharge,
    "cutoff": scenario_cutoff,
}


def main(names):
    try:
        subprocess.run(["gz", "--versions"], capture_output=True, check=False)
    except FileNotFoundError:
        print("SKIP: 'gz' not on PATH; Gazebo Sim is required for this test.")
        return 0
    results = {}
    for name in names or SCENARIOS:
        print(f"{name}:")
        try:
            results[name] = SCENARIOS[name]()
        except subprocess.TimeoutExpired:
            results[name] = check("finished within the timeout", False)
    print("\nFEATURES:", "PASS" if all(results.values()) else "FAIL",
          {k: ("PASS" if v else "FAIL") for k, v in results.items()})
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
