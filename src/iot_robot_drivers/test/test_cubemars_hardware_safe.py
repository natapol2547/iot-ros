"""cubemars_hardware_safe end to end, against fake_cubemars on a virtual CAN bus.

Runs ros2_control_node with the real motor plugin, the bringup URDF
(iot_robot_bringup/urdf/iot_robot.urdf.xacro, reading a motors.yaml written by the test)
and the robot's controllers.yaml, spawns the robot's controllers and commands them. The
emulated motors log every command frame, which is what the tests check.

Needs a vcan interface in IOT_TEST_CAN_INTERFACE (test_cubemars.py shows how to get one
without root) and the workspace built and sourced. The ROS domain is
IOT_TEST_ROS_DOMAIN_ID (default 91), with discovery limited to localhost.
"""

import math
import os
import signal
import subprocess
import time

import pytest

CAN_INTERFACE = os.environ.get("IOT_TEST_CAN_INTERFACE")
if not CAN_INTERFACE:
    pytest.skip("set IOT_TEST_CAN_INTERFACE to a vcan interface to run the ros2_control "
                "tests", allow_module_level=True)

rclpy = pytest.importorskip("rclpy")
xacro = pytest.importorskip("xacro")
from ament_index_python.packages import (  # noqa: E402
    PackageNotFoundError, get_package_prefix, get_package_share_directory)
from controller_manager_msgs.srv import (  # noqa: E402
    ListControllers, ListHardwareComponents, SetHardwareComponentState, SwitchController)
from geometry_msgs.msg import TwistStamped  # noqa: E402
from lifecycle_msgs.msg import State  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64MultiArray, String  # noqa: E402

from iot_robot_drivers.fake_cubemars import (  # noqa: E402
    MODE_CURRENT, MODE_POSITION, MODE_SET_ORIGIN, MODE_SPEED, FakeCubeMars)

try:
    for package in ("cubemars_hardware_safe", "diff_drive_controller",
                    "position_controllers", "joint_state_broadcaster"):
        get_package_prefix(package)
    BRINGUP = get_package_share_directory("iot_robot_bringup")
    CONTROLLER_MANAGER = os.path.join(get_package_prefix("controller_manager"), "lib",
                                      "controller_manager")
except PackageNotFoundError as err:
    pytest.skip(f"package {err} is not built or not sourced", allow_module_level=True)

URDF = os.path.join(BRINGUP, "urdf", "iot_robot.urdf.xacro")
CONTROLLERS = os.path.join(BRINGUP, "config", "controllers.yaml")
DOMAIN_ID = int(os.environ.get("IOT_TEST_ROS_DOMAIN_ID", "91"))

LEFT, RIGHT, YAW, PITCH = 12, 13, 10, 11
MOTOR_IDS = (LEFT, RIGHT, YAW, PITCH)
ERPM_PER_RAD_S = 14 * 10 * 60.0 / (2.0 * math.pi)
WHEEL_RADIUS = 0.0754
WHEEL_SEPARATION = 0.349
# URDF limits of the gizmo joints, and max_acceleration in the bringup URDF
YAW_LIMIT = 0.785398
GIZMO_VELOCITY = 0.6
GIZMO_ACCELERATION = 3.0
# Gizmo stall guard parameters in the bringup URDF
STALL_TIME = 0.5
STALL_RELEASE = 1.0
STALL_RECOVERIES = 3
# Longest period the plugin slews over in one cycle (kMaxSlewPeriod)
MAX_SLEW_PERIOD = 0.05

MOTORS_YAML = """\
motors:
  wheel_joint_left: {{can_id: 12, direction: 1}}
  wheel_joint_right: {{can_id: 13, direction: -1}}
  gizmo_yaw_joint: {{can_id: 10, direction: {yaw_direction}, zero_on_start: true}}
  gizmo_pitch_joint: {{can_id: 11, direction: 1, zero_on_start: true}}
"""
ALL_CONTROLLERS = ("joint_state_broadcaster", "diff_drive_controller", "gizmo_controller")


class Robot:
    """Emulated motors, ros2_control_node and a test node that talks to it."""

    def __init__(self, tmp_path, yaw_direction=1, gizmo_mode="can", prepare=None):
        self.tmp_path = tmp_path
        self.fake = FakeCubeMars(CAN_INTERFACE, ids=MOTOR_IDS)
        if prepare:
            with self.fake.lock:
                prepare(self.fake)
        self.control = None
        self.context = rclpy.context.Context()
        rclpy.init(context=self.context, domain_id=DOMAIN_ID)
        self.node = rclpy.create_node("hardware_test", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.joints = {}
        self.joint_state_count = 0
        self.node.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.cmd_vel = self.node.create_publisher(
            TwistStamped, "/diff_drive_controller/cmd_vel", 10)
        self.gizmo_commands = self.node.create_publisher(
            Float64MultiArray, "/gizmo_controller/commands", 10)
        self.list_controllers = self.node.create_client(
            ListControllers, "/controller_manager/list_controllers")
        self.list_hardware = self.node.create_client(
            ListHardwareComponents, "/controller_manager/list_hardware_components")
        self.set_hardware = self.node.create_client(
            SetHardwareComponentState, "/controller_manager/set_hardware_component_state")
        self.switch = self.node.create_client(
            SwitchController, "/controller_manager/switch_controller")

        motors = tmp_path / "motors.yaml"
        motors.write_text(MOTORS_YAML.format(yaw_direction=yaw_direction))
        urdf = xacro.process_file(URDF, mappings={
            "can_interface": CAN_INTERFACE, "motors": str(motors),
            "gizmo_mode": gizmo_mode}).toxml()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.description = self.node.create_publisher(String, "/robot_description", latched)
        self.description.publish(String(data=urdf))

        self.env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN_ID),
                        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
        arguments = ["--ros-args", "--params-file", CONTROLLERS]
        self.log_path = tmp_path / "ros2_control_node.log"
        self.log_file = open(self.log_path, "w")
        self.control = subprocess.Popen(
            [os.path.join(CONTROLLER_MANAGER, "ros2_control_node"), *arguments],
            stdout=self.log_file, stderr=subprocess.STDOUT, env=self.env,
            start_new_session=True)

    # ROS helpers -----------------------------------------------------------------

    def on_joints(self, msg):
        self.joint_state_count += 1
        for index, name in enumerate(msg.name):
            self.joints[name] = (
                msg.position[index] if index < len(msg.position) else math.nan,
                msg.velocity[index] if index < len(msg.velocity) else math.nan)

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)

    def wait(self, condition, timeout, message, every=None):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                pytest.fail(f"{message}\n--- ros2_control_node log ---\n{self.log()}")
            if every:
                every()
            self.spin(0.02)

    def call(self, client, request, timeout=10.0):
        self.wait(lambda: client.service_is_ready(), timeout,
                  f"{client.srv_name} is not available")
        future = client.call_async(request)
        self.wait(future.done, timeout, f"{client.srv_name} did not answer")
        return future.result()

    def log(self):
        self.log_file.flush()
        return self.log_path.read_text()

    def hardware_states(self):
        response = self.call(self.list_hardware, ListHardwareComponents.Request())
        return {component.name: component.state.label for component in response.component}

    def controller_states(self):
        response = self.call(self.list_controllers, ListControllers.Request())
        return {controller.name: controller.state for controller in response.controller}

    def set_hardware_state(self, name, state_id, label):
        request = SetHardwareComponentState.Request(
            name=name, target_state=State(id=state_id, label=label))
        return self.call(self.set_hardware, request).ok

    def switch_controllers(self, activate=(), deactivate=()):
        request = SwitchController.Request(
            activate_controllers=list(activate), deactivate_controllers=list(deactivate),
            strictness=SwitchController.Request.STRICT)
        request.timeout.sec = 5
        return self.call(self.switch, request).ok

    def wait_for_hardware(self, expected, timeout=10.0):
        states = {}

        def reached():
            states.update(self.hardware_states())
            return all(states.get(name) == label for name, label in expected.items())
        self.wait(reached, timeout, f"hardware did not reach {expected}: {states}")

    def spawn(self, *controllers, timeout=40.0):
        spawner = subprocess.run(
            [os.path.join(CONTROLLER_MANAGER, "spawner"), *controllers,
             "--param-file", CONTROLLERS, "--controller-manager-timeout", "20"],
            env=self.env, capture_output=True, text=True, timeout=timeout)
        assert spawner.returncode == 0, (
            f"spawner failed:\n{spawner.stdout}{spawner.stderr}\n--- log ---\n{self.log()}")

    def drive(self, linear=0.0, angular=0.0, seconds=0.0):
        """Publish cmd_vel at 20 Hz for seconds (once if 0) while spinning."""
        deadline = time.monotonic() + seconds
        while True:
            msg = TwistStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.twist.linear.x = float(linear)
            msg.twist.angular.z = float(angular)
            self.cmd_vel.publish(msg)
            if time.monotonic() >= deadline:
                return
            self.spin(0.05)

    def point_gizmo(self, yaw, pitch):
        self.gizmo_commands.publish(Float64MultiArray(data=[float(yaw), float(pitch)]))

    def joint(self, name):
        return self.joints.get(name, (math.nan, math.nan))

    def motor_position(self, can_id):
        with self.fake.lock:
            return self.fake.motors[can_id].position_deg

    def interrupt(self, timeout=15.0):
        """SIGINT ros2_control_node, as ros2 launch does on Ctrl+C; returns its exit code."""
        os.killpg(self.control.pid, signal.SIGINT)
        return self.control.wait(timeout=timeout)

    def close(self):
        if self.control is not None and self.control.poll() is None:
            try:
                self.interrupt()
            except subprocess.TimeoutExpired:
                os.killpg(self.control.pid, signal.SIGKILL)
                self.control.wait()
        self.log_file.close()
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.context)
        self.fake.close()


@pytest.fixture
def start_robot(tmp_path):
    robots = []

    def start(**kwargs):
        robot = Robot(tmp_path, **kwargs)
        robots.append(robot)
        return robot
    yield start
    for robot in robots:
        robot.close()


def ends_with_stop(commands, since=None, brake_time=0.3):
    """True if commands after since are zero speed for about brake_time, then a release."""
    commands = [command for command in commands if since is None or command.time >= since]
    if not commands or (commands[-1].mode, commands[-1].value) != (MODE_CURRENT, 0.0):
        return False
    braking = []
    for command in reversed(commands[:-1]):
        if (command.mode, command.value) != (MODE_SPEED, 0.0):
            break
        braking.append(command)
    return len(braking) >= 5 and braking[0].time - braking[-1].time >= brake_time - 0.05


def assert_stopped(robot, can_ids, since):
    for can_id in can_ids:
        assert robot.fake.wait_for(
            lambda: ends_with_stop(robot.fake.commands(can_id), since), 3.0), (
            f"CAN ID {can_id} was not stopped: "
            f"{[str(c) for c in robot.fake.commands(can_id, since=since)][-8:]}")


def test_gizmo_is_zeroed_then_clamped_and_slewed_by_the_plugin(start_robot):
    def prepare(fake):
        fake.motors[YAW].set_position(30.0)
        fake.motors[PITCH].set_position(-20.0)
    robot = start_robot(yaw_direction=-1, prepare=prepare)
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    # The bringup URDF switches the controller manager's joint limiter off for the gizmo
    # joints, so only the plugin limits their commands
    for joint in ("gizmo_yaw_joint", "gizmo_pitch_joint"):
        assert f"Joint limits are disabled for joint '{joint}'" in robot.log()

    for can_id in (YAW, PITCH):
        commands = robot.fake.commands(can_id)
        modes = [command.mode for command in commands]
        # Released, then a temporary origin (1 byte, 0), before any position command
        assert modes[:2] == [MODE_CURRENT, MODE_SET_ORIGIN], [str(c) for c in commands]
        assert commands[1].data == b"\x00"
        assert MODE_POSITION not in modes
        assert abs(robot.motor_position(can_id)) < 0.05
    assert "Could not zero" not in robot.log()

    robot.spawn(*ALL_CONTROLLERS)
    robot.wait(lambda: abs(robot.joint("gizmo_yaw_joint")[0]) < 0.01
               and abs(robot.joint("gizmo_pitch_joint")[0]) < 0.01, 5.0,
               "the zeroed gizmo does not read 0 in /joint_states")
    # Holding position 0 before the first command
    robot.spin(0.3)
    assert robot.fake.commands(YAW, MODE_POSITION)
    assert abs(robot.motor_position(YAW)) < 0.05

    # Both beyond their limits: yaw to its upper limit, pitch stays at its upper limit 0
    start = time.monotonic()
    robot.point_gizmo(2.0, 0.5)
    robot.wait(lambda: abs(robot.joint("gizmo_yaw_joint")[0] - YAW_LIMIT) < 0.005, 5.0,
               "yaw did not reach its upper limit")
    elapsed = time.monotonic() - start
    # Trapezoidal profile: 0.2 s up to full speed, about 0.22 s braking (slew.hpp plans the
    # braking with 90 % of the limit), the rest at full speed
    assert elapsed > 0.9 * (YAW_LIMIT / GIZMO_VELOCITY + GIZMO_VELOCITY / GIZMO_ACCELERATION)
    robot.spin(0.2)
    # direction -1: the motor turns the other way
    assert robot.motor_position(YAW) == pytest.approx(-45.0, abs=0.05)

    # From the last frame before the command, so that the first step from rest counts too
    frames = robot.fake.commands(YAW, MODE_POSITION)
    targets = [command.value for command in frames if command.time >= start]
    targets.insert(0, [command.value for command in frames if command.time < start][-1])
    steps = [b - a for a, b in zip(targets, targets[1:])]
    assert min(targets) == pytest.approx(-45.0, abs=1e-3)
    assert all(step <= 1e-6 for step in steps), "the yaw target moved back"
    # 0.6 rad/s over one 20 ms cycle is 0.69 deg; a late cycle may slew up to 50 ms (1.72)
    full_step = math.degrees(GIZMO_VELOCITY * 0.02)
    longest_step = math.degrees(GIZMO_VELOCITY * MAX_SLEW_PERIOD)
    assert max(abs(step) for step in steps) < longest_step + 0.01
    cruise = sorted(abs(step) for step in steps if abs(step) > 0.5 * full_step)
    assert len(cruise) >= 30
    assert cruise[len(cruise) // 2] == pytest.approx(full_step, abs=0.1)
    # The acceleration limit: the target starts and stops gradually instead of moving a
    # full step at once. The first step is at most a * dt^2 even for a 50 ms cycle (0.43
    # deg; 0.07 deg at 20 ms). At 20 ms the first three steps cover 0.41 deg and the last
    # three 0.19 deg, against 2.06 deg and at least 1.37 deg with the velocity limit alone.
    # A single 50 ms cycle among them raises the first three to at most 0.98 deg, because
    # the speed it reaches carries into the next steps, and the last three to at most 0.37
    # deg, so the 1.2 deg bound holds with one late cycle but not necessarily with two
    moving = [abs(step) for step in steps if abs(step) > 1e-6]
    first_step = math.degrees(GIZMO_ACCELERATION * MAX_SLEW_PERIOD ** 2)
    assert moving[0] < first_step + 0.01, moving[:5]
    assert sum(moving[:3]) < 1.2, moving[:5]
    assert sum(moving[-3:]) < 1.2, moving[-5:]
    assert moving[-1] < first_step + 0.01, moving[-5:]
    pitch_targets = [command.value for command in robot.fake.commands(PITCH, MODE_POSITION)]
    assert max(pitch_targets) <= 1e-3, "pitch was commanded above its upper limit"

    robot.point_gizmo(0.0, -0.3)
    robot.wait(lambda: abs(robot.joint("gizmo_pitch_joint")[0] + 0.3) < 0.005, 5.0,
               "pitch did not reach -0.3 rad")
    robot.wait(lambda: abs(robot.joint("gizmo_yaw_joint")[0]) < 0.005, 5.0,
               "yaw did not return to 0")
    assert robot.motor_position(PITCH) == pytest.approx(math.degrees(-0.3), abs=0.1)
    # The jumps above would each make the controller manager's limiter log an error
    assert "out of limits" not in robot.log()


def test_a_reversed_gizmo_command_turns_the_target_round_gradually(start_robot):
    # The per-frame velocity change cannot be checked here: the frames carry no period and
    # their reception times jitter by milliseconds, which at 20 ms cycles is as large as
    # the change itself (test_slew.cpp checks it exactly). A reversal at full speed shows
    # the limit in the positions alone. With the velocity limit alone, the target would
    # turn round within the one cycle that receives the new command
    robot = start_robot()
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    robot.spawn(*ALL_CONTROLLERS)

    def yaw_target():
        frames = robot.fake.commands(YAW, MODE_POSITION)
        return frames[-1].value if frames else math.nan
    robot.point_gizmo(0.7, 0.0)
    # Cruising at full speed, still far from where it would brake for 0.7 rad (36 deg)
    robot.wait(lambda: yaw_target() > 12.0, 5.0, "yaw did not move towards 0.7 rad")
    reversed_at = time.monotonic()
    robot.point_gizmo(-0.5, 0.0)
    robot.wait(lambda: abs(robot.joint("gizmo_yaw_joint")[0] + 0.5) < 0.005, 6.0,
               "yaw did not reach -0.5 rad after the reversal")
    # The joint comes within 0.005 rad a few cycles before the target lands on the command
    robot.spin(0.2)

    frames = robot.fake.commands(YAW, MODE_POSITION)
    after = [command for command in frames if command.time >= reversed_at]
    targets = [[command.value for command in frames if command.time < reversed_at][-1]]
    targets += [command.value for command in after]
    peak = targets.index(max(targets))
    # Braking from 0.6 rad/s at 3 rad/s^2 carries the target on by v^2 / (2 a) = 3.4 deg in
    # continuous time, and in steps by 3.09 deg at 20 ms and at least 2.58 deg even if
    # every cycle took 50 ms. Whatever it travelled before the command arrived comes on top
    assert targets[peak] - targets[0] >= 2.4, targets[:peak + 2]
    # At the turning point the speed passes through zero: the steps on either side of it
    # are at most a * dt^2 (0.43 deg for a 50 ms cycle) instead of full steps
    turn_step = math.degrees(GIZMO_ACCELERATION * MAX_SLEW_PERIOD ** 2)
    assert targets[peak] - targets[peak - 1] < turn_step + 0.01, targets[peak - 3:peak + 4]
    assert targets[peak] - targets[peak + 1] < turn_step + 0.01, targets[peak - 3:peak + 4]
    # Stopping takes v / a = 0.2 s of cycles. The highest frame comes at most two cycles
    # before that time is up, so it arrives at least 0.1 s after the new command was sent
    assert after[peak - 1].time - reversed_at >= (
        GIZMO_VELOCITY / GIZMO_ACCELERATION - 2 * MAX_SLEW_PERIOD - 0.01)
    # It never jumps on its way back, and ends exactly on the new command
    steps = [b - a for a, b in zip(targets, targets[1:])]
    assert max(abs(step) for step in steps) < math.degrees(
        GIZMO_VELOCITY * MAX_SLEW_PERIOD) + 0.01
    assert targets[-1] == pytest.approx(math.degrees(-0.5), abs=1e-3)


def test_wheels_turn_the_robot_the_right_way(start_robot):
    robot = start_robot()
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    robot.spawn("joint_state_broadcaster", "diff_drive_controller")

    start = time.monotonic()
    robot.drive(linear=0.2, seconds=1.0)
    wheel = 0.2 / WHEEL_RADIUS
    left = robot.fake.commands(LEFT, MODE_SPEED, start)[-1].value
    right = robot.fake.commands(RIGHT, MODE_SPEED, start)[-1].value
    # Left motor direction 1, right motor direction -1 (motors.yaml)
    assert left == pytest.approx(wheel * ERPM_PER_RAD_S, abs=2.0)
    assert right == pytest.approx(-wheel * ERPM_PER_RAD_S, abs=2.0)
    for name in ("wheel_joint_left", "wheel_joint_right"):
        position, velocity = robot.joint(name)
        assert velocity == pytest.approx(wheel, rel=0.02), name
        assert position > 1.0, name

    # Turning left in place: the left wheel backwards, the right wheel forwards, which
    # is the same motor direction for both mirror-mounted motors
    start = time.monotonic()
    robot.drive(angular=1.0, seconds=1.0)
    wheel = 1.0 * WHEEL_SEPARATION / 2.0 / WHEEL_RADIUS
    assert robot.fake.commands(LEFT, MODE_SPEED, start)[-1].value == pytest.approx(
        -wheel * ERPM_PER_RAD_S, abs=2.0)
    assert robot.fake.commands(RIGHT, MODE_SPEED, start)[-1].value == pytest.approx(
        -wheel * ERPM_PER_RAD_S, abs=2.0)
    assert robot.joint("wheel_joint_left")[1] == pytest.approx(-wheel, rel=0.02)
    assert robot.joint("wheel_joint_right")[1] == pytest.approx(wheel, rel=0.02)


def test_deactivating_a_component_stops_only_its_motors(start_robot):
    robot = start_robot()
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    robot.spawn(*ALL_CONTROLLERS)
    robot.drive(linear=0.2, seconds=0.5)

    since = time.monotonic()
    assert robot.set_hardware_state("WheelSystem", State.PRIMARY_STATE_INACTIVE, "inactive")
    assert_stopped(robot, (LEFT, RIGHT), since)
    robot.drive(linear=0.2, seconds=0.5)
    # No wheel commands once inactive; the gizmo keeps holding its position
    assert robot.fake.commands(LEFT, MODE_SPEED, time.monotonic() - 0.3) == []
    assert robot.fake.commands(YAW, MODE_POSITION, time.monotonic() - 0.3)
    assert robot.hardware_states()["GizmoSystem"] == "active"

    since = time.monotonic()
    assert robot.set_hardware_state("GizmoSystem", State.PRIMARY_STATE_INACTIVE, "inactive")
    assert_stopped(robot, (YAW, PITCH), since)
    robot.spin(0.3)
    assert robot.fake.commands(YAW, MODE_POSITION, time.monotonic() - 0.2) == []


def test_deactivating_a_controller_stops_the_motors_it_drove(start_robot):
    # The upstream plugin sends nothing for a joint that no controller commands, so
    # without the plugin's own stop the motor would keep its last command until its CAN
    # timeout (if one is set at all)
    robot = start_robot()
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    robot.spawn(*ALL_CONTROLLERS)
    robot.point_gizmo(0.3, -0.2)
    robot.drive(linear=0.2, seconds=1.0)

    since = time.monotonic()
    assert robot.switch_controllers(deactivate=["diff_drive_controller"])
    assert_stopped(robot, (LEFT, RIGHT), since)
    assert ("No controller commands wheel_joint_left (CAN ID 12) any more: zero speed for "
            "300 ms, then release" in robot.log())
    robot.spin(0.3)
    # Nothing more for the wheels; the gizmo keeps holding its position
    assert robot.fake.commands(LEFT, since=time.monotonic() - 0.2) == []
    assert robot.fake.commands(YAW, MODE_POSITION, time.monotonic() - 0.2)
    assert robot.fake.commands(YAW, MODE_SPEED, since) == []
    assert robot.hardware_states() == {"WheelSystem": "active", "GizmoSystem": "active"}

    # Reactivated, the wheels are driven again
    assert robot.switch_controllers(activate=["diff_drive_controller"])
    start = time.monotonic()
    robot.drive(linear=0.2, seconds=0.5)
    recent = robot.fake.commands(LEFT, MODE_SPEED, start)
    assert recent and recent[-1].value > 1000.0

    since = time.monotonic()
    assert robot.switch_controllers(deactivate=["gizmo_controller"])
    robot.drive(linear=0.2, seconds=0.5)
    assert_stopped(robot, (YAW, PITCH), since)
    robot.drive(linear=0.2, seconds=0.3)
    assert robot.fake.commands(YAW, since=time.monotonic() - 0.2) == []
    recent = robot.fake.commands(LEFT, MODE_SPEED, time.monotonic() - 0.2)
    assert recent and recent[-1].value > 1000.0
    assert robot.controller_states()["joint_state_broadcaster"] == "active"


def test_a_gizmo_fault_stops_both_gizmo_motors_and_leaves_the_wheels(start_robot):
    robot = start_robot()
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    robot.spawn(*ALL_CONTROLLERS)
    robot.drive(linear=0.2, seconds=0.5)

    since = time.monotonic()
    robot.fake.inject_fault(PITCH, 7)
    robot.drive(linear=0.2, seconds=1.5)
    assert_stopped(robot, (YAW, PITCH), since)
    assert "gizmo_pitch_joint (CAN ID 11) reports fault 7: motor stall" in robot.log()
    assert robot.hardware_states() == {"WheelSystem": "active", "GizmoSystem": "unconfigured"}
    controllers = robot.controller_states()
    assert controllers["diff_drive_controller"] == "active"
    assert controllers["gizmo_controller"] == "inactive"
    # The broadcaster reads the gizmo state interfaces too, so it is stopped with them
    assert controllers["joint_state_broadcaster"] == "inactive"
    # The wheels are still driven
    recent = robot.fake.commands(LEFT, MODE_SPEED, time.monotonic() - 0.3)
    assert recent and recent[-1].value > 1000.0
    assert robot.control.poll() is None


def test_a_silent_wheel_motor_stops_both_wheels_and_leaves_the_gizmo(start_robot):
    robot = start_robot()
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    robot.spawn(*ALL_CONTROLLERS)
    robot.drive(linear=0.2, seconds=0.5)

    since = time.monotonic()
    robot.fake.silence(RIGHT)
    robot.drive(linear=0.2, seconds=1.0)
    assert_stopped(robot, (LEFT, RIGHT), since)
    assert "No status frames from the motor on wheel_joint_right (CAN ID 13)" in robot.log()
    assert robot.hardware_states() == {"WheelSystem": "unconfigured", "GizmoSystem": "active"}
    controllers = robot.controller_states()
    assert controllers["diff_drive_controller"] == "inactive"
    assert controllers["joint_state_broadcaster"] == "inactive"
    assert controllers["gizmo_controller"] == "active"
    assert robot.fake.commands(YAW, MODE_POSITION, time.monotonic() - 0.3)
    assert robot.control.poll() is None


def test_fixed_gizmo_mode_leaves_the_gizmo_motors_alone(start_robot):
    robot = start_robot(gizmo_mode="fixed")
    robot.wait_for_hardware({"WheelSystem": "active"})
    assert robot.hardware_states() == {"WheelSystem": "active"}
    robot.spawn("joint_state_broadcaster", "diff_drive_controller")
    robot.drive(linear=0.2, seconds=0.5)
    assert robot.fake.commands(LEFT, MODE_SPEED)
    assert robot.fake.commands(YAW) == [] and robot.fake.commands(PITCH) == []


def test_a_failed_zero_names_the_joint_and_stops_the_gizmo(start_robot):
    def prepare(fake):
        fake.motors[YAW].set_position(30.0)
        fake.motors[YAW].ignore_origin = True
    robot = start_robot(prepare=prepare)
    # controller_manager treats a component that fails to activate at start-up as fatal
    robot.wait(lambda: robot.control.poll() is not None, 15.0,
               "ros2_control_node kept running after a failed activation")
    assert robot.control.returncode != 0
    assert ("Could not zero gizmo_yaw_joint (CAN ID 10): it reads 30.0 deg"
            in robot.log())
    for can_id in (YAW, PITCH):
        assert ends_with_stop(robot.fake.commands(can_id))
        assert robot.fake.commands(can_id, MODE_POSITION) == []
    for can_id in (LEFT, RIGHT):
        assert all(command.value == 0.0 for command in robot.fake.commands(can_id))


def stall_recoveries(commands):
    """Split one motor's command log at each zero-speed run that follows a position command.

    Returns a list of (stop, released, resumed) times: the first zero-speed frame, the first
    zero-current frame after it, and the next position frame (None if there is none yet).
    """
    recoveries = []
    previous = None
    for command in commands:
        stop = (command.mode, command.value) == (MODE_SPEED, 0.0)
        if stop and previous == MODE_POSITION:
            recoveries.append([command.time, None, None])
        elif recoveries and recoveries[-1][2] is None:
            if command.mode == MODE_CURRENT and recoveries[-1][1] is None:
                recoveries[-1][1] = command.time
            elif command.mode == MODE_POSITION:
                recoveries[-1][2] = command.time
        previous = command.mode
    return [tuple(recovery) for recovery in recoveries]


def test_a_stalled_gizmo_joint_recovers_and_resumes_from_where_it_was_left(start_robot):
    def prepare(fake):
        # Blocked, but without load until the target moves: a load from the start would
        # stall the joint while it holds position 0, before it gets its command
        fake.motors[YAW].stuck = True
    robot = start_robot(prepare=prepare)
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    robot.spawn(*ALL_CONTROLLERS)
    robot.point_gizmo(0.5, -0.2)
    robot.wait(lambda: any(command.value > 0.5
                           for command in robot.fake.commands(YAW, MODE_POSITION)), 5.0,
               "the yaw target did not move towards its command")
    with robot.fake.lock:
        # 1.0 A * 0.127 Nm/A * 10 = 1.27 Nm, above stall_effort 1.0 Nm
        robot.fake.motors[YAW].load_current_a = 1.0
    loaded = time.monotonic()
    robot.wait(lambda: robot.fake.commands(YAW, MODE_SPEED), 5.0,
               "the stall guard did not trip")
    stop = robot.fake.commands(YAW, MODE_SPEED)[0].time
    assert stop - loaded >= STALL_TIME - 0.05

    # Released after the zero-speed phase: moved by hand meanwhile, and free again
    robot.wait(lambda: robot.fake.commands(YAW, MODE_CURRENT, stop), 2.0,
               "the stalled yaw was not released")
    count = robot.joint_state_count
    with robot.fake.lock:
        robot.fake.motors[YAW].set_position(10.0)
        robot.fake.motors[YAW].stuck = False
        robot.fake.motors[YAW].load_current_a = 0.0
    robot.wait(lambda: robot.fake.commands(YAW, MODE_POSITION, stop), 3.0,
               "the stalled yaw was not commanded again")
    resumed = robot.fake.commands(YAW, MODE_POSITION, stop)[0]
    # Its target restarts from where it was left, at rest, instead of jumping back to the
    # target it stalled on: the first frame is at most one step from rest away (a * dt^2,
    # 0.43 deg for a 50 ms cycle)
    first_step = math.degrees(GIZMO_ACCELERATION * MAX_SLEW_PERIOD ** 2)
    assert resumed.value == pytest.approx(10.0, abs=first_step + 0.05)
    assert STALL_RELEASE - 0.05 <= resumed.time - stop <= STALL_RELEASE + 0.4

    # Meanwhile the yaw only got zero speed, then zero current
    during = [command for command in robot.fake.commands(YAW, since=stop)
              if command.time < resumed.time]
    assert all((command.mode, command.value) in ((MODE_SPEED, 0.0), (MODE_CURRENT, 0.0))
               for command in during), [str(command) for command in during]
    braking = [command for command in during if command.mode == MODE_SPEED]
    releasing = [command for command in during if command.mode == MODE_CURRENT]
    assert len(braking) >= 5 and braking[-1].time - braking[0].time >= 0.25
    assert releasing and releasing[0].time > braking[-1].time
    # The pitch, the controllers and /joint_states (the camera TF) carried on
    pitch = robot.fake.commands(PITCH, MODE_POSITION, stop)
    assert len([command for command in pitch if command.time < resumed.time]) >= 25
    assert robot.joint_state_count - count >= 5
    assert robot.hardware_states() == {"WheelSystem": "active", "GizmoSystem": "active"}
    controllers = robot.controller_states()
    assert all(controllers[name] == "active" for name in ALL_CONTROLLERS), controllers

    # From there it drives back to the command it stalled on, within the slew limits. A
    # joint held where it was left would stall again, which counts towards the latch
    robot.wait(lambda: abs(robot.joint("gizmo_yaw_joint")[0] - 0.5) < 0.005, 5.0,
               "yaw did not reach 0.5 rad after the recovery")
    back = [command.value for command in robot.fake.commands(YAW, MODE_POSITION, stop)]
    assert all(b >= a - 1e-6 for a, b in zip(back, back[1:])), "the yaw target moved back"
    assert max(b - a for a, b in zip(back, back[1:])) < (
        math.degrees(GIZMO_VELOCITY * MAX_SLEW_PERIOD) + 0.01)
    assert robot.joint("gizmo_pitch_joint")[0] == pytest.approx(-0.2, abs=0.005)
    log = robot.log()
    assert ("gizmo_yaw_joint (CAN ID 10) has pushed with 1.27 Nm (stall_effort 1.00 Nm) for "
            in log)
    assert "at 0.0 deg (target " in log
    assert ("command 28.6 deg, velocity 0.00 rad/s). Stall 1 of 3 allowed per minute: "
            "releasing it for 1000 ms" in log)
    assert ("gizmo_yaw_joint (CAN ID 10) recovered from the stall: it resumes from 10.0 deg, "
            "where it was left, and follows its position commands again" in log)
    assert "Stopping the motors of GizmoSystem" not in log


def test_the_stall_guard_stops_a_blocked_gizmo(start_robot):
    # A joint that keeps stalling is really blocked (or zeroed in the wrong pose): it
    # recovers from stall_recoveries stalls within a minute, and the next one stops both
    # gizmo motors
    def prepare(fake):
        fake.motors[YAW].stuck = True
        fake.motors[YAW].load_current_a = 1.0
    robot = start_robot(prepare=prepare)
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    robot.spawn(*ALL_CONTROLLERS)
    robot.point_gizmo(0.5, 0.0)
    # Each stall takes stall_time to detect and stall_release to recover from: about 5 s
    robot.wait(lambda: "This is stall 4 within 60 s" in robot.log(), 15.0,
               "the stall guard did not stop the gizmo on the 4th stall")
    log = robot.log()
    assert log.count("gizmo_yaw_joint (CAN ID 10) has pushed with 1.27 Nm") == 4
    for stall in range(1, STALL_RECOVERIES + 1):
        assert f"Stall {stall} of 3 allowed per minute" in log
    assert ("recovers from at most 3 (stall_recoveries): it is blocked or against a hard "
            "stop" in log)
    assert log.count("recovered from the stall: it resumes from 0.0 deg") == STALL_RECOVERIES

    last_position = robot.fake.commands(YAW, MODE_POSITION)[-1].time
    assert_stopped(robot, (YAW, PITCH), last_position)
    recoveries = stall_recoveries(robot.fake.commands(YAW))
    assert len(recoveries) == STALL_RECOVERIES + 1, recoveries
    pushing_since = robot.fake.commands(YAW, MODE_POSITION)[0].time
    for stop, released, resumed in recoveries[:-1]:
        assert stop - pushing_since >= STALL_TIME - 0.05
        assert released - stop >= 0.25
        assert STALL_RELEASE - 0.05 <= resumed - stop <= STALL_RELEASE + 0.4
        pushing_since = resumed
    assert recoveries[-1][0] - pushing_since >= STALL_TIME - 0.05
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "unconfigured"})


def test_a_joint_pushed_past_its_limit_keeps_its_controller(start_robot):
    # With the controller manager's joint limiter on the gizmo joints (switched off in
    # the bringup URDF), the first command here would raise an error and the controller
    # manager would deactivate gizmo_controller
    robot = start_robot()
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    # Pushed 5 deg above the pitch upper limit (0) and held there
    with robot.fake.lock:
        robot.fake.motors[PITCH].set_position(5.0)
        robot.fake.motors[PITCH].stuck = True
    robot.spin(0.2)
    robot.spawn(*ALL_CONTROLLERS)
    start = time.monotonic()
    robot.point_gizmo(0.0, 0.0)
    robot.spin(1.0)
    assert robot.control.poll() is None, robot.log()
    assert robot.controller_states()["gizmo_controller"] == "active"
    targets = [command.value for command in robot.fake.commands(PITCH, MODE_POSITION)]
    # The target starts where the joint is, then slews down to the limit
    assert targets[0] == pytest.approx(5.0, abs=0.2)
    later = [command.value for command in robot.fake.commands(PITCH, MODE_POSITION, start)]
    assert later[-1] == pytest.approx(0.0, abs=1e-3)
    assert max(abs(b - a) for a, b in zip(later, later[1:])) < (
        math.degrees(GIZMO_VELOCITY * MAX_SLEW_PERIOD) + 0.01)
    assert "out of limits" not in robot.log()


def test_stopping_the_controller_manager_stops_every_motor(start_robot):
    robot = start_robot()
    robot.wait_for_hardware({"WheelSystem": "active", "GizmoSystem": "active"})
    robot.spawn(*ALL_CONTROLLERS)
    robot.drive(linear=0.2, seconds=0.5)
    since = time.monotonic()
    robot.interrupt()
    assert_stopped(robot, MOTOR_IDS, since)
