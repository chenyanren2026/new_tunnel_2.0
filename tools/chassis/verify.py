"""Check the installed mux/output/server and staged RMCS receiver, without motors."""
import argparse
from contextlib import ExitStack
import math
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import time
from unittest.mock import Mock

from ament_index_python.packages import get_package_prefix, get_package_share_path
from geometry_msgs.msg import Twist
import yaml

from check_launch import check

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "src/tunnel_nav_ros/scripts"))
from chassis_velocity_output import ChassisVelocityOutput


def twist(values):
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = map(float, values)
    return msg


def check_output():
    output = Mock(driver_frame="chassis")
    for values in [(0, -.4, .25), (.3, .2, -.4), (0, 0, .5), (0, 0, 0)]:
        ChassisVelocityOutput.forward(output, twist(values))
        output.publisher.publish.assert_called_with(twist(values))
    output.buffer.lookup_transform.assert_not_called()
    ChassisVelocityOutput.forward(output, twist((.3, math.nan, .4)))
    output.publisher.publish.assert_called_with(Twist())
    ChassisVelocityOutput.forward(output, twist((.3, .2, .4)))
    output.last_command -= .3
    ChassisVelocityOutput.watchdog(output)
    output.publisher.publish.assert_called_with(Twist())
    output.driver_frame = "gimbal_yaw"
    q = output.buffer.lookup_transform.return_value.transform.rotation
    q.x, q.y, q.z, q.w = 0., 0., -math.sqrt(.5), math.sqrt(.5)
    ChassisVelocityOutput.forward(output, twist((.3, .4, -.5)))
    result = output.publisher.publish.call_args.args[0]
    assert math.isclose(result.linear.x, .4) and math.isclose(result.linear.y, -.3)
    assert result.angular.z == -.5
    print("PASS chassis and gimbal frames, signed vy/wz, invalid input and output watchdog")


def parameters(values):
    return [arg for k, v in values.items() for arg in ("-p", f"{k}:={v}")]


def executable(package, name):
    return get_package_prefix(package) + f"/lib/{package}/{name}"


def loopback(receiver, port):
    import rclpy
    from autopilot_interfaces.msg import VelStamped

    def stop(process):
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    with ExitStack() as stack:
        def start(cmd, **kwargs):
            proc = subprocess.Popen(cmd, **kwargs)
            stack.callback(stop, proc)
            return proc

        client = start(receiver, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        def read():
            if not select.select([client.stdout], [], [], 5)[0]:
                raise TimeoutError("No receiver response")
            return client.stdout.readline().strip()

        if read() != "ready":
            raise RuntimeError("Receiver startup failure")
        ns = f"/xin_probe_{os.getpid()}"
        ros = ["--ros-args", "-r", f"__ns:={ns}"]
        config = get_package_share_path("tunnel_nav_ros") / "config/twist_mux.yaml"
        start([executable("twist_mux", "twist_mux"), *ros, "--params-file", str(config),
               "-r", "cmd_vel_out:=cmd_vel_selected"])
        start([executable("tunnel_nav_ros", "chassis_velocity_output.py"), *ros,
               "-p", "driver_frame:=chassis"])
        server = start([executable("autopilot_server", "autopilot_server_node"), *ros,
                        *parameters(dict(easynav_chassis="true", pilot_data_sending_port=port,
                                         pilot_data_sending_host="127.0.0.1",
                                         state_data_receiving_port=0))])
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("probe", namespace=ns)
        stack.callback(node.destroy_node)
        nav = node.create_publisher(Twist, "cmd_vel_nav", 10)
        tunnel = node.create_publisher(Twist, "cmd_vel_tunnel", 10)
        spin = node.create_publisher(VelStamped, "autopilot/decision/spin", 10)

        def sample(ticks=1):
            print(ticks, file=client.stdin, flush=True)
            return tuple(map(float, read().split()))

        def expect(pub, values):
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                if server.poll() is not None:
                    raise RuntimeError("Server exited")
                competing = VelStamped()
                competing.header.stamp = node.get_clock().now().to_msg()
                competing.vel = 2.5
                spin.publish(competing)
                if pub is not None:
                    pub.publish(twist(values))
                if pub is tunnel:
                    nav.publish(twist((.9, 0, 0)))
                rclpy.spin_once(node, timeout_sec=.03)
                actual = sample()
                if actual == (*values, 1, *values):
                    return
            raise AssertionError((actual, values))

        expect(nav, (0, -.4, .3))
        expect(nav, (.2, .3, -.4))
        expect(nav, (0, 0, .5))
        expect(nav, (0, 0, 0))
        expect(tunnel, (.3, -.2, -.1))
        expect(None, (0, 0, 0))
        expect(tunnel, (.1, .2, .3))
        stop(server)
        time.sleep(.1)
        sample()
        assert sample(101) == (0,) * 7
        print("PASS ROS mux -> chassis output -> autopilot_server -> UDP -> chassis target")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", type=Path)
    parser.add_argument("--udp", action="store_true", help="also run isolated localhost test")
    args = parser.parse_args()
    stage = args.stage.resolve()
    os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_DOMAIN_ID="183",
                      RCUTILS_LOGGING_USE_STDOUT="0")
    check()
    check_output()
    profile = yaml.safe_load((stage / "reATRM/src/bringup/config/tunnel-easynav.yaml").read_text())
    assert profile["chassis_controller"]["ros__parameters"]["easynav_chassis"]
    client = profile["auto_pilot_component"]["ros__parameters"]
    assert client["pilot_data_receiving_host"] == "127.0.0.1"
    assert client["pilot_data_receiving_port"] == 42331
    client.update(state_data_update_cycles=60000, state_data_sending_port=0,
                  pilot_data_receiving_port=0)
    params = dict(**client, easynav_chassis="true", translational_velocity_limit=1.0,
                  angular_velocity_limit=1.0, autopilot_spin_velocity_default=2.0)
    build = ["bash", HERE / "build_receiver.sh", stage / "reATRM"]
    subprocess.run([*build, stage / "offline", stage / "navATRM"], check=True)
    subprocess.run([stage / "offline", "--ros-args", *parameters(params)], check=True, timeout=15)
    if args.udp:
        subprocess.run([*build, stage / "receiver"], check=True)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        params["pilot_data_receiving_port"] = port
        loopback([stage / "receiver", "--ros-args", *parameters(params)], port)


if __name__ == "__main__":
    main()
