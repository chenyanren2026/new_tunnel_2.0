#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""check_easynav_stack.py -- offline consistency check for the EasyNav stack.

The EasyNav stack is configured by plain YAML files and by NOTHING else: there
is no Nav2-style parameter server, no plugin validation at load time, and a
wrong key is silently ignored.  This tool re-derives the cross-file invariants
that the stack depends on and reports every violation without ROS, colcon or a
robot -- so the parameters can be checked from Windows before they ever reach
the Ubuntu machine.

What it validates (each line explains the failure it prevents):

  * the seven node sections exist, because SystemNode hard-codes those names
    and a re-typed section is dropped without an error;
  * the tunnel costmap filter is LAST in costmap.filters -- otherwise the
    inflation filter refills the bores with 253s and the A* planner rejects
    them, which is the exact Nav2 failure this migration removes;
  * every repainted corridor is wider than the folded chassis, and its cost
    stays < 253 (the planner rejects cells >= 253);
  * the tunnel filter and the tunnel node resolve the SAME tunnels.yaml;
  * robot_limits cover what the TDT tracker commands (v_max, a_long_max,
    a_decel_max, yaw_rate_max) and the omni lateral velocity is not clamped
    away by the internal velocity smoother;
  * use_cmd_vel_stamped matches twist_mux's use_stamped, so the two halves of
    the cmd_vel wire speak the same message type;
  * frames match the TDT node and the TF tree that actually exists
    (map -> odom -> chassis, nothing else);
  * the controller's goal tolerance is not looser than the GoalManager's,
    because a controller that stops early makes a goal that never completes;
  * referenced files exist (map, tunnels table).

Exit code 0 when nothing failed; warnings do not fail the run.

Usage:
    python tools/check_easynav_stack.py
    python tools/check_easynav_stack.py --stack src/tunnel_nav_ros/config/easynav_stack.yaml
"""
import argparse
import os
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Costmap constants (easynav_costmap_common/cost_values.hpp). The A* neighbour
# loop skips cell_cost >= LETHAL, and INSCRIBED_INFLATED_OBSTACLE is the
# boundary the planner also treats as blocked while smoothing.
NO_INFORMATION = 255
LETHAL_OBSTACLE = 254
INSCRIBED_INFLATED_OBSTACLE = 253
MAX_NON_OBSTACLE = 252

NODE_SECTIONS = [
    "system_node",
    "sensors_node",
    "maps_manager_node",
    "localizer_node",
    "planner_node",
    "controller_node",
]


class Report(object):
    def __init__(self):
        self.failed = 0
        self.warned = 0
        self.passed = 0

    def ok(self, msg):
        self.passed += 1
        print("  [ ok ] " + msg)

    def warn(self, msg):
        self.warned += 1
        print("  [warn] " + msg)

    def fail(self, msg):
        self.failed += 1
        print("  [FAIL] " + msg)

    def check(self, cond, ok_msg, fail_msg):
        if cond:
            self.ok(ok_msg)
        else:
            self.fail(fail_msg)
        return bool(cond)

    def close(self, cond, ok_msg, fail_msg):
        if not cond:
            self.fail(fail_msg)
        else:
            self.ok(ok_msg)


def load_yaml(path, rep, what):
    if not os.path.isfile(path):
        rep.fail(what + " not found: " + path)
        return None
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)
    except Exception as exc:  # noqa: BLE001 - report, do not crash
        rep.fail(what + " is not valid YAML (" + path + "): " + str(exc))
        return None
    if not isinstance(data, dict):
        rep.fail(what + " is empty or not a mapping: " + path)
        return None
    rep.ok(what + " parsed: " + os.path.relpath(path, ROOT))
    return data


def section(stack, name):
    blk = stack.get(name) or {}
    return blk.get("ros__parameters") or {}


def param_block(doc, preferred=None):
    """Return the ros__parameters of a single-node YAML (twist_mux.yaml,
    tunnel_nav.param.yaml).  Those files wrap their settings in one node name;
    easynav_stack.yaml does not, it is keyed by seven node names."""
    if not doc:
        return {}
    if preferred and preferred in doc:
        return section(doc, preferred)
    for key, val in doc.items():
        if isinstance(val, dict) and "ros__parameters" in val:
            return section(doc, key)
    return doc


def num(d, key, default=None):
    v = d.get(key, default)
    if isinstance(v, bool):
        return None
    if isinstance(v, (int, float)):
        return float(v)
    return None


def nested(d, path, default=None):
    cur = d
    for key in path.split("."):
        if not isinstance(cur, dict) or key not in cur:
            return default
        cur = cur[key]
    return cur


def check_sections(stack, rep):
    print("node sections")
    for name in NODE_SECTIONS:
        blk = stack.get(name)
        if blk is None:
            rep.fail("missing top-level section '" + name +
                     "' (SystemNode hard-codes that node name)")
        elif not isinstance(blk.get("ros__parameters"), dict):
            rep.fail("section '" + name + "' has no ros__parameters block")
        else:
            rep.ok("'" + name + "' present")
    if stack.get("recovery_node") is None:
        rep.warn("recovery_node is not configured: no recovery behaviour at all "
                 "(enable the commented block once easynav_diagnostic_recovery is installed)")


def check_frames(sys_p, tdt, rep):
    print("frames / TF")
    map_frame = sys_p.get("map_frame", "map")
    odom_frame = sys_p.get("odom_frame", "odom")
    robot_frame = sys_p.get("robot_frame", "base_link")
    footprint = sys_p.get("robot_footprint_frame", "base_footprint")
    rep.check(map_frame == tdt.get("map_frame", "map"),
              "map_frame matches the TDT node (" + str(map_frame) + ")",
              "map_frame " + str(map_frame) + " != tunnel_nav.param map_frame " +
              str(tdt.get("map_frame")))
    rep.check(robot_frame == tdt.get("base_frame", "chassis"),
              "robot_frame matches the TDT node (" + str(robot_frame) + ")",
              "robot_frame " + str(robot_frame) + " != tunnel_nav.param base_frame " +
              str(tdt.get("base_frame")) + " -- there is no such TF frame")
    if footprint != robot_frame:
        rep.warn("robot_footprint_frame '" + str(footprint) + "' differs from robot_frame '" +
                 str(robot_frame) + "': the chassis tree publishes no separate footprint frame")
    else:
        rep.ok("robot_footprint_frame reuses robot_frame")
    if sys_p.get("world_frame") not in (None, map_frame):
        rep.warn("world_frame '" + str(sys_p.get("world_frame")) +
                 "' is not the map frame; only map/odom/chassis exist in TF")
    else:
        rep.ok("world_frame is the map frame")


def check_geometry(sys_p, tdt, rep):
    print("robot geometry")
    geo = sys_p.get("robot_geometry") or {}
    radius = num(geo, "radius")
    inscribed = num(geo, "inscribed_radius")
    height = num(geo, "height")
    half_width = num(tdt, "footprint_half_width", 0.33)
    rep.check(inscribed is not None and inscribed > 0.0,
              "inscribed_radius = " + str(inscribed) + " m",
              "inscribed_radius missing or <= 0 (that is the value inflation actually uses)")
    if radius is not None and inscribed is not None and radius < inscribed:
        rep.warn("radius " + str(radius) + " < inscribed_radius " + str(inscribed) +
                 ": radius is informational only, keep them consistent anyway")
    rep.check(height is not None and height > 0.0,
              "robot height = " + str(height) + " m",
              "robot_geometry.height missing or <= 0")
    if half_width is not None and inscribed is not None:
        rep.check(abs(inscribed - half_width) < 0.05,
                  "inscribed_radius is within 5 cm of the folded half width " + str(half_width) + " m",
                  "inscribed_radius " + str(inscribed) + " vs folded half width " + str(half_width) +
                  " m: the costmap footprint does not match the robot")


def check_filters(mm, rep, tunnels_path, rep_args):
    print("costmap filters")
    costmap = mm.get("costmap") or {}
    filters = costmap.get("filters") or []
    if not filters:
        rep.fail("costmap.filters is empty: no obstacle/inflation/tunnel filtering at all")
        return
    rep.ok("filters = " + str(filters))
    if "tunnel" not in filters:
        rep.fail("no 'tunnel' filter in costmap.filters: bores stay inflated to 253 and "
                 "the A* planner will refuse to enter them")
    elif filters[-1] != "tunnel":
        rep.fail("'tunnel' is not the LAST filter: the manager rebuilds and inflates the "
                 "dynamic map every cycle, so 'inflation' after it refills the bores")
    else:
        rep.ok("'tunnel' runs last (after the rebuild + inflation)")
    for name in ("obstacles", "inflation"):
        if name not in filters:
            rep.warn("filter '" + name + "' absent; obstacles from the scan are then ignored"
                     if name == "obstacles" else
                     "filter 'inflation' absent; the planner will drive right up to walls")
    if "obstacles" in filters and "tunnel" in filters and filters.index("obstacles") > filters.index("tunnel"):
        rep.fail("'obstacles' runs after 'tunnel': scan hits would re-block the bores")

    tunnel = costmap.get("tunnel") or {}
    plugin = str(tunnel.get("plugin", ""))
    rep.check(plugin.endswith("TunnelCostmapFilter"),
              "tunnel filter plugin: " + plugin,
              "tunnel filter plugin is '" + plugin + "', expected easynav_tunnel/TunnelCostmapFilter")
    rep.check(bool(tunnel.get("enabled", True)),
              "tunnel filter enabled",
              "tunnel filter is disabled; bores will be blocked again")

    cost_axis = axis_cost(tunnel, "axis")
    cost_edge = axis_cost(tunnel, "edge")
    if cost_axis is not None:
        rep.check(cost_axis < INSCRIBED_INFLATED_OBSTACLE,
                  "cost.axis = " + fmt(cost_axis) + " < 253 (planner may traverse)",
                  "cost.axis = " + fmt(cost_axis) + " >= 253: A* treats it as an obstacle, "
                  "the bore is closed again")
    if cost_edge is not None:
        rep.check(cost_edge < INSCRIBED_INFLATED_OBSTACLE,
                  "cost.edge = " + fmt(cost_edge) + " < 253",
                  "cost.edge = " + fmt(cost_edge) + " >= 253: wall-adjacent cells become "
                  "impassable and the valid corridor narrows to a sliver")
    if cost_axis is not None and cost_edge is not None:
        rep.check(cost_axis <= cost_edge,
                  "axis cost is not higher than the wall cost",
                  "cost.axis " + fmt(cost_axis) + " > cost.edge " + fmt(cost_edge) +
                  ": the planner will hug the bore walls")

    paint = tunnel.get("paint") or {}
    scale = num(paint, "width_scale", 1.0)
    margin = num(paint, "margin", 0.02)
    half = num(paint, "axis_band")
    if half is None:
        rep.warn("paint.axis_band is not set (cheap band defaults to 0.16 m)")

    # tunnel filter file resolution: package + tunnels_file
    pkg_name = tunnel.get("package")
    rel = tunnel.get("tunnels_file")
    if rel:
        if os.path.isabs(str(rel)):
            resolved = str(rel) if os.path.isfile(str(rel)) else None
        else:
            # ament maps <share>/<package>/<relative> onto the source tree, so
            # a relative tunnels_file is checked against src/<package>/<rel>.
            cand = os.path.join(ROOT, "src", str(pkg_name or "tunnel_nav_ros"), str(rel))
            resolved = cand if os.path.isfile(cand) else None
        if resolved is None:
            rep.fail("tunnels_file '" + str(rel) + "' does not exist inside package '" +
                     str(pkg_name) + "' (checked src/" + str(pkg_name) + "/" + str(rel) + ")")
        else:
            rep.ok("tunnels_file resolves inside the package: " + os.path.relpath(resolved, ROOT))
            if tunnels_path and os.path.isfile(tunnels_path):
                same = os.path.normcase(os.path.abspath(resolved)) ==                        os.path.normcase(os.path.abspath(tunnels_path))
                rep.check(same,
                          "filter and TDT node read the same tunnels table",
                          "filter reads " + str(rel) + " but --tunnels points at " +
                          tunnels_path + ": the two would disagree about the geometry")
    return scale, margin


def axis_cost(tunnel, key):
    # Accept both 'cost: {axis: 40}' and a dotted key 'cost.axis'.
    cost = tunnel.get("cost")
    if isinstance(cost, dict) and key in cost:
        v = cost.get(key)
        return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None
    v = tunnel.get("cost." + key)
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def check_bores(bores, sys_p, tdt, scale, margin, rep):
    print("bore geometry vs robot")
    geo = sys_p.get("robot_geometry") or {}
    inscribed = num(geo, "inscribed_radius") or 0.0
    half_width = num(tdt, "footprint_half_width", 0.33) or 0.33
    if not bores:
        rep.warn("no bores to check (tunnels table empty)")
        return
    for bore in bores:
        name = str(bore.get("id") or bore.get("name") or "?")
        width = num(bore, "width")
        if width is None:
            rep.fail("bore '" + name + "' has no width")
            continue
        painted_half = 0.5 * width * (scale or 1.0) - (margin or 0.0)
        rep.ok("bore '" + name + "': width " + fmt(width) + " m -> painted half width " +
               fmt(painted_half) + " m")
        if painted_half < half_width:
            rep.fail("bore '" + name + "' painted half width " + fmt(painted_half) +
                     " m < folded half width " + fmt(half_width) +
                     " m: the corridor is narrower than the robot")
        if painted_half < inscribed:
            rep.warn("bore '" + name + "' painted half width " + fmt(painted_half) +
                     " m < inscribed_radius " + fmt(inscribed) +
                     " m: the planner may still label the interior as inscribed")
        if painted_half <= 0.0:
            rep.fail("bore '" + name + "' paint collapses (width_scale/margin)")


def check_limits(ctl, omni, tdt, rep):
    print("velocity limits")
    lim = ctl.get("robot_limits") or {}
    max_lin = num(lim, "max_linear_vel")
    min_lin = num(lim, "min_linear_vel")
    max_ang = num(lim, "max_angular_vel")
    acc = num(lim, "max_linear_acc")
    dec = num(lim, "max_linear_decel")
    v_max = num(tdt, "v_max")
    a_long = num(tdt, "a_long_max")
    a_dec = num(tdt, "a_decel_max")
    yaw_rate = num(tdt, "yaw_rate_max")
    max_lat_cmd = num(tdt, "max_lat_cmd")
    if max_lin is None:
        rep.fail("controller_node.robot_limits.max_linear_vel missing (defaults to 0.5 m/s)")
    else:
        rep.check(max_lin >= (v_max or 0.0),
                  "max_linear_vel " + fmt(max_lin) + " >= TDT v_max " + fmt(v_max),
                  "max_linear_vel " + fmt(max_lin) + " < TDT v_max " + fmt(v_max) +
                  ": the smoother truncates the tunnel node's commands")
        if max_lat_cmd is not None:
            rep.check(max_lin >= max_lat_cmd,
                      "max_linear_vel also caps lateral motion at " + fmt(max_lin) +
                      " >= max_lat_cmd " + fmt(max_lat_cmd),
                      "the internal velocity smoother clamps linear.y to max_linear_vel (" +
                      fmt(max_lin) + "), below TDT max_lat_cmd " + fmt(max_lat_cmd))
    if min_lin is not None and max_lat_cmd is not None:
        rep.check(min_lin <= 0.0,
                  "min_linear_vel < 0 keeps reverse/lateral corrections possible",
                  "min_linear_vel " + fmt(min_lin) + " > 0 forbids reverse motion")
    if max_ang is not None and yaw_rate is not None:
        rep.check(max_ang >= yaw_rate,
                  "max_angular_vel " + fmt(max_ang) + " >= TDT yaw_rate_max " + fmt(yaw_rate),
                  "max_angular_vel " + fmt(max_ang) + " < TDT yaw_rate_max " + fmt(yaw_rate))
    if acc is not None and a_long is not None:
        rep.check(acc >= a_long,
                  "max_linear_acc " + fmt(acc) + " >= TDT a_long_max " + fmt(a_long),
                  "max_linear_acc " + fmt(acc) + " < TDT a_long_max " + fmt(a_long))
    if dec is not None and a_dec is not None:
        rep.check(dec >= a_dec,
                  "max_linear_decel " + fmt(dec) + " >= TDT a_decel_max " + fmt(a_dec),
                  "max_linear_decel " + fmt(dec) + " < TDT a_decel_max " + fmt(a_dec))

    lat = num(omni, "max_lateral_vel")
    if lat is not None and max_lin is not None:
        rep.check(lat <= max_lin,
                  "omni max_lateral_vel " + fmt(lat) + " <= max_linear_vel " + fmt(max_lin),
                  "omni max_lateral_vel " + fmt(lat) + " > max_linear_vel " + fmt(max_lin) +
                  ": the velocity smoother silently clamps lateral commands")
    elif max_lin is not None:
        rep.warn("omni max_lateral_vel not set: it defaults to max_linear_vel (" +
                 fmt(max_lin) + ")")


def check_tolerances(sys_p, omni, rep):
    print("goal tolerances")
    pos = num(sys_p, "position_tolerance")
    ang = num(sys_p, "angle_tolerance")
    cpos = num(omni, "xy_goal_tolerance")
    cang = num(omni, "yaw_goal_tolerance")
    if pos is None:
        rep.warn("system_node.position_tolerance not set (default 0.03 m may be unreachable)")
    if ang is None:
        rep.warn("system_node.angle_tolerance not set (default 0.01 rad = 0.6 deg is unreachable)")
    if pos is not None and cpos is not None:
        rep.check(cpos <= pos + 1e-9,
                  "controller xy tolerance " + fmt(cpos) + " m <= goal tolerance " + fmt(pos) + " m",
                  "controller xy tolerance " + fmt(cpos) + " m > goal tolerance " + fmt(pos) +
                  " m: the controller stops first and the goal never completes")
    if ang is not None and cang is not None:
        rep.check(cang <= ang + 1e-9,
                  "controller yaw tolerance " + fmt(cang) + " rad <= goal tolerance " + fmt(ang) + " rad",
                  "controller yaw tolerance " + fmt(cang) + " rad > goal tolerance " + fmt(ang) +
                  " rad: the goal never completes")


def check_cmd_vel_wire(ctl, mux, rep):
    print("cmd_vel wire")
    stamped = bool(ctl.get("use_cmd_vel_stamped", False))
    mux_stamped = bool(mux.get("use_stamped", False))
    rep.check(stamped == mux_stamped,
              "use_cmd_vel_stamped == twist_mux use_stamped (" + str(stamped) + ")",
              "controller publishes " + ("TwistStamped" if stamped else "Twist") +
              " but twist_mux expects " + ("TwistStamped" if mux_stamped else "Twist"))
    topics = mux.get("topics") or {}
    if isinstance(topics, list):
        topics = {str(i): t for i, t in enumerate(topics)}
    prio = {}
    for entry in topics.values():
        if isinstance(entry, dict) and entry.get("topic"):
            prio[str(entry.get("topic"))] = entry.get("priority")
    for want in ("cmd_vel_nav", "cmd_vel_tunnel"):
        rep.check(want in prio,
                  "twist_mux input '" + want + "' configured",
                  "twist_mux has no input '" + want + "' (found: " +
                  ", ".join(prio.keys()) + ")")
    if "cmd_vel_tunnel" in prio and "cmd_vel_nav" in prio:
        rep.check(float(prio["cmd_vel_tunnel"]) > float(prio["cmd_vel_nav"]),
                  "tunnel priority " + str(prio["cmd_vel_tunnel"]) + " > nav priority " +
                  str(prio["cmd_vel_nav"]) + " (TDT always wins on the wire)",
                  "tunnel priority " + str(prio["cmd_vel_tunnel"]) + " <= nav priority " +
                  str(prio["cmd_vel_nav"]) + ": EasyNav would outvote the tunnel node")


def check_files(mm, rep, map_override):
    print("referenced files")
    costmap = mm.get("costmap") or {}
    rel = costmap.get("map_path_file")
    pkg_name = str(costmap.get("package") or "tunnel_nav_ros")
    if map_override:
        rep.check(os.path.isfile(map_override),
                  "map file exists: " + map_override,
                  "map file not found: " + map_override)
    elif rel:
        cand = os.path.join(ROOT, "src", pkg_name, str(rel))
        rep.check(os.path.isfile(cand),
                  "map_path_file resolves: " + os.path.relpath(cand, ROOT),
                  "map_path_file '" + str(rel) + "' not found in src/" + pkg_name)


def check_sensors(sn, rep):
    print("sensors")
    sensors = sn.get("sensors") or []
    if not sensors:
        rep.fail("sensors_node.sensors is empty: no obstacles reach the costmap")
        return
    rep.ok("sensors = " + str(sensors))
    found = False
    for name in sensors:
        cfg = sn.get(str(name)) or {}
        topic = str(cfg.get("topic", ""))
        typ = str(cfg.get("type", ""))
        if "LaserScan" in typ or "PointCloud" in typ:
            found = True
            rep.check(topic != "",
                      "sensor '" + str(name) + "' subscribes '" + topic + "'",
                      "sensor '" + str(name) + "' has no topic")
    if not found:
        rep.fail("no 2D/3D range sensor declared under sensors_node")


def check_obstacles(mm, rep):
    print("obstacle filter heights")
    costmap = mm.get("costmap") or {}
    obs = costmap.get("obstacles") or {}
    min_h = num(obs, "min_height")
    if min_h is None:
        rep.warn("costmap.obstacles.min_height not set: the stock 0.1 m filter drops a 2D "
                 "scan that sits at chassis height")
    else:
        rep.check(min_h <= 0.09,
                  "obstacles.min_height " + fmt(min_h) + " m keeps a scan at chassis height",
                  "obstacles.min_height " + fmt(min_h) + " m is above the scan plane (~0.09 m): "
                  "every obstacle would be filtered out")


def fmt(v):
    if v is None:
        return "?"
    if isinstance(v, float) and abs(v - round(v)) < 1e-9:
        return str(int(round(v)))
    return ("%.3f" % float(v)).rstrip("0").rstrip(".")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--stack", default=os.path.join(
        ROOT, "src", "tunnel_nav_ros", "config", "easynav_stack.yaml"))
    ap.add_argument("--tunnels", default=os.path.join(
        ROOT, "src", "tunnel_nav_ros", "config", "tunnels.yaml"))
    ap.add_argument("--tdt", default=os.path.join(
        ROOT, "src", "tunnel_nav_ros", "config", "tunnel_nav.param.yaml"))
    ap.add_argument("--mux", default=os.path.join(
        ROOT, "src", "tunnel_nav_ros", "config", "twist_mux.yaml"))
    ap.add_argument("--map", default=None, help="override the map yaml path to require")
    args = ap.parse_args(argv)

    rep = Report()
    print("checking the EasyNav stack configuration")
    print("  repo: " + ROOT)
    stack = load_yaml(args.stack, rep, "easynav_stack.yaml")
    tunnels_doc = load_yaml(args.tunnels, rep, "tunnels.yaml")
    tdt_doc = load_yaml(args.tdt, rep, "tunnel_nav.param.yaml")
    mux_doc = load_yaml(args.mux, rep, "twist_mux.yaml")
    if stack is None:
        print("")
        print("ABORT: the stack file is unreadable")
        return 1

    sys_p = section(stack, "system_node")
    sn = section(stack, "sensors_node")
    mm = section(stack, "maps_manager_node")
    ctl = section(stack, "controller_node")
    omni = ctl.get("omni") or {}
    tdt_values = param_block(tdt_doc, "tunnel_nav")
    mux = param_block(mux_doc, "twist_mux")

    check_sections(stack, rep)
    check_frames(sys_p, dict(tdt_values), rep)
    check_geometry(sys_p, dict(tdt_values), rep)
    scale, margin = check_filters(mm, rep, args.tunnels, None)
    bores = (tunnels_doc or {}).get("tunnels") or []
    check_bores(bores, sys_p, dict(tdt_values), scale or 1.0, margin if margin is not None else 0.02, rep)
    check_limits(ctl, omni, dict(tdt_values), rep)
    check_tolerances(sys_p, omni, rep)
    check_sensors(sn, rep)
    check_obstacles(mm, rep)
    check_files(mm, rep, args.map)
    if mux:
        check_cmd_vel_wire(ctl, mux, rep)
    else:
        rep.warn("twist_mux.yaml unreadable: cmd_vel arbitration not checked")

    print("")
    print("passed: %d   warnings: %d   failed: %d" % (rep.passed, rep.warned, rep.failed))
    if rep.failed:
        print("RESULT: FAIL")
        return 1
    print("RESULT: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
