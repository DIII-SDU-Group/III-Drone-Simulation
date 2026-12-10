"""The simulated charger/gripper board (magnetic_charger_gripper_sim) with
III's bench interlock plugin (iii_drone_simulation/IIIBenchInterlock), as
Supervision starts it in SIM.

Runs the board against a fake Gazebo latch (gz-transport only, no Gazebo
server, its own gz partition) and fakes PX4, Core's awareness and the mission
status in the session's ROS domain (conftest): the bench OPEN is refused on
the cable and in a cable mission mode, and opens once otherwise.
"""

import os
import subprocess
import threading
import time
import uuid

import pytest

rclpy = pytest.importorskip("rclpy")
gz_transport = pytest.importorskip("gz.transport13")
from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from ament_index_python.packages import get_package_prefix  # noqa: E402
from lifecycle_msgs.msg import Transition  # noqa: E402
from lifecycle_msgs.srv import ChangeState, GetState  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import (  # noqa: E402
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from iii_drone_interfaces.msg import CombinedDroneAwareness, MissionModeRegistryEntry, MissionModeStatus  # noqa: E402
from magnetic_charger_gripper_interfaces.msg import GripperCommandState  # noqa: E402
from magnetic_charger_gripper_interfaces.srv import GripperBenchOpen  # noqa: E402
from px4_msgs.msg import VehicleLandDetected, VehicleStatus  # noqa: E402

NODE = "/payload/charger_gripper/charger_gripper"
INTERLOCK = "iii_drone_simulation/IIIBenchInterlock"
LATCHED = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     history=QoSHistoryPolicy.KEEP_LAST, depth=1)


class FakeLatch:
    """The Gazebo latch: latched on a conductor until an "open" command."""

    def __init__(self):
        self.node = gz_transport.Node()
        self.commands = []
        self.latched = True
        self.publisher = self.node.advertise("/sim/charger_gripper/state", StringMsg)
        self.node.subscribe(StringMsg, "/sim/charger_gripper/command", self._on_command)
        self.closed = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _on_command(self, msg):
        self.commands.append(msg.data)
        if msg.data == "open":
            self.latched = False

    def _run(self):
        while not self.closed:
            msg = StringMsg()
            msg.data = (f"armed={int(self.latched)};triggered={int(self.latched)};"
                        f"latched={int(self.latched)};conductor=test_conductor")
            self.publisher.publish(msg)
            time.sleep(0.05)

    def close(self):
        self.closed = True
        self.thread.join(timeout=2.0)


def test_iii_bench_interlock_refuses_on_the_cable_and_in_cable_modes():
    os.environ["GZ_PARTITION"] = f"iii_bench_interlock_test_{uuid.uuid4().hex[:8]}"
    os.environ["GZ_IP"] = "127.0.0.1"
    rclpy.init()
    latch = FakeLatch()
    node = rclpy.create_node("iii_bench_interlock_plugin_test")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    location = {"value": 1}  # ON_GROUND
    status_pub = node.create_publisher(VehicleStatus, "/fmu/out/vehicle_status_v1", qos_profile_sensor_data)
    land_pub = node.create_publisher(VehicleLandDetected, "/fmu/out/vehicle_land_detected", qos_profile_sensor_data)
    awareness_pub = node.create_publisher(
        CombinedDroneAwareness, "/control/maneuver_controller/combined_drone_awareness", 10)
    mission_pub = node.create_publisher(MissionModeStatus, "/mission/status", LATCHED)
    commanded = []
    node.create_subscription(GripperCommandState, "/payload/charger_gripper/gripper_commanded",
                             commanded.append, LATCHED)

    def publish():
        status, land = VehicleStatus(), VehicleLandDetected()
        status.arming_state = 1  # disarmed
        land.landed = land.maybe_landed = land.ground_contact = True
        status_pub.publish(status)
        land_pub.publish(land)
        awareness = CombinedDroneAwareness()
        awareness.drone_location = location["value"]
        awareness_pub.publish(awareness)

    node.create_timer(0.1, publish)

    def set_mission_modes(active):
        msg = MissionModeStatus()
        for key in active:
            entry = MissionModeRegistryEntry()
            entry.mode_key = key
            entry.active = True
            msg.modes.append(entry)
        mission_pub.publish(msg)

    set_mission_modes([])
    executable = os.path.join(
        get_package_prefix("magnetic_charger_gripper_sim"), "lib", "magnetic_charger_gripper_sim",
        "sim_charger_gripper_node")
    process = subprocess.Popen([executable, "--ros-args", "-p", f"bench_interlock:={INTERLOCK}"],
                               env=dict(os.environ), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    output = []
    threading.Thread(target=lambda: output.extend(process.stdout), daemon=True).start()

    def call(client, request, timeout=10.0):
        assert client.wait_for_service(timeout_sec=20.0), "".join(output[-50:])
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert future.done(), "".join(output[-50:])
        return future.result()

    def bench_open():
        request = GripperBenchOpen.Request()
        request.confirmation = GripperBenchOpen.Request.CONFIRMATION
        request.requested_by = "test@sim"
        return call(bench, request)

    try:
        assert node.create_client(GetState, f"{NODE}/get_state").wait_for_service(timeout_sec=20.0)
        change_state = node.create_client(ChangeState, f"{NODE}/change_state")
        for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request()
            request.transition = Transition(id=transition)
            assert call(change_state, request).success, "".join(output[-50:])
        assert any("Bench interlock: " + INTERLOCK in line for line in output), "".join(output[-50:])
        bench = node.create_client(GripperBenchOpen, "/payload/charger_gripper/bench_open")
        deadline = time.monotonic() + 6.0
        while not (commanded and commanded[-1].board_status == 1) and time.monotonic() < deadline:
            time.sleep(0.05)
        assert commanded and commanded[-1].command == GripperCommandState.COMMAND_CLOSE, "".join(output[-50:])

        set_mission_modes(["cable_charging"])
        time.sleep(0.5)
        refused = bench_open()
        assert refused.response == GripperBenchOpen.Response.RESPONSE_REFUSED
        assert refused.message == "bench OPEN refused: the cable mission mode cable_charging is active"

        set_mission_modes([])
        location["value"] = 3  # ON_CABLE
        time.sleep(0.5)
        refused = bench_open()
        assert refused.response == GripperBenchOpen.Response.RESPONSE_REFUSED
        assert refused.message == "bench OPEN refused: Core reports the aircraft on the cable"
        assert "open" not in latch.commands

        location["value"] = 1
        time.sleep(0.5)
        accepted = bench_open()
        assert accepted.response == GripperBenchOpen.Response.RESPONSE_SUCCESS, accepted.message
        deadline = time.monotonic() + 3.0
        while "open" not in latch.commands and time.monotonic() < deadline:
            time.sleep(0.05)
        assert "open" in latch.commands
    finally:
        process.terminate()
        process.wait(timeout=10)
        latch.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
