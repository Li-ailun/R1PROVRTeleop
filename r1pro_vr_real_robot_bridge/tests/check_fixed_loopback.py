"""Run the two real 18D launchers with synthetic feedback on an empty local ROS domain."""
import argparse
import json
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Pose
from hdas_msg.msg import FeedbackStatus, FeedbackStatusDetail
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, String
from teleoperation_msg_ros2.msg import VrPose

from r1pro_real_bridge.core import MODEL_JOINT_NAMES, RESET_JOINT_POSITIONS, positions_in_name_order

ROOT = Path(__file__).resolve().parents[1]
TORSO_FAULTS = {8192: "BOARD_OVER_TEMPERATURE", 131072: "BLOCKAGE_PROTECTION"}


def check_reentry(log):
    # Synthetic feedback remains fixed. On re-entry every FK target must
    # return to that feedback even if the previous MPC policy moved.
    for key in ("Left EE State:", "Right EE State:", "Body EE State (torso_link4):"):
        entries = [line.split(key)[1].strip() for line in log.splitlines() if key in line]
        assert len(entries) == 2 and entries[0] == entries[1], (key, entries)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--torso-error", type=int, choices=TORSO_FAULTS,
                        help="Inject a torso fault while ACTIVE without running monitor.sh")
    fault = parser.parse_args().torso_error
    if (os.environ.get("ROS_LOCALHOST_ONLY") != "1" or
            os.environ.get("ROS_DOMAIN_ID") != "96" or
            os.environ.get("R1PRO_REAL_DRY_RUN") != "true"):
        raise RuntimeError("This test requires ROS_LOCALHOST_ONLY=1, ROS_DOMAIN_ID=96, R1PRO_REAL_DRY_RUN=true")
    env = dict(os.environ, R1PRO_REAL_DRY_RUN="true", R1PRO_REAL_MOTION_ENABLED="true")
    rclpy.init()
    node = rclpy.create_node("r1pro_fixed_base_loopback")
    children = []
    logs = ROOT / "cache/loopback"
    if fault:
        logs = logs / f"torso_{fault}_{time.time_ns()}"
        env["R1PRO_DRY_RUN_SAFETY_LOG_DIR"] = str(logs / "safety")
    logs.mkdir(parents=True, exist_ok=True)

    def launch(name):
        with (logs / (name + ".log")).open("w") as stream:
            process = subprocess.Popen([str(ROOT / f"scripts/{name}.sh")], cwd=ROOT, env=env,
                                       start_new_session=True, stdout=stream, stderr=subprocess.STDOUT)
        children.append(process)
        return process

    def spin_until(fn, seconds, stage):
        deadline = time.monotonic() + seconds
        while not fn():
            if time.monotonic() > deadline or any(p.poll() is not None for p in children):
                raise RuntimeError(f"{stage} failed, inspect {logs} and latest gates {gates[-4:]}")
            rclpy.spin_once(node, timeout_sec=0.02)
        print("PASS", stage, flush=True)

    try:
        time.sleep(1.)
        other = [name for name in node.get_node_names() if name != node.get_name()
                 and not name.startswith("_ros2cli_daemon_96_")]
        if other:
            raise RuntimeError(f"Use an empty test domain, found {other}")
        feedback = []
        torso = FeedbackStatus(name_id="TORSO_ERROR", errors=[
            FeedbackStatusDetail(name=f"w{i}") for i in range(1, 5)])
        for group, values in (("torso", RESET_JOINT_POSITIONS[:4]), ("arm_left", RESET_JOINT_POSITIONS[4:11]),
                              ("arm_right", RESET_JOINT_POSITIONS[11:]), ("gripper_left", [80.]), ("gripper_right", [80.])):
            feedback.append((node.create_publisher(JointState, "/hdas/feedback_"+group, 1),
                             JointState(position=list(values))))
            if group in ("torso", "arm_left", "arm_right"):
                feedback.append((node.create_publisher(FeedbackStatus, "/hdas/feedback_status_"+group, 1),
                                 torso if group == "torso" else FeedbackStatus()))
        vr = VrPose(control_mode=2)
        for part, x in (("head",0.), ("left", -0.3), ("right", 0.3)):
            setattr(vr, part+"_position", [x, 1., 0.2])
            setattr(vr, part+"_quaternion", [0., 0., 0., 1.])
        vr_pub = node.create_publisher(VrPose, "/vr_pose", 1)
        node.create_timer(0.01, lambda: [pub.publish(msg) for pub, msg in feedback])
        node.create_timer(1/30, lambda: vr_pub.publish(vr))
        gates, arms, poses, sent, fsms = [], [], {}, [], []
        stops, safety = [], []
        node.create_subscription(Bool, "/r1pro/real/ocs2_emergency_stop", lambda m: stops.append(m.data), 10)
        node.create_subscription(String, "/r1pro/real/safety/state", lambda m: safety.append(m.data), 10)
        node.create_subscription(String, "/r1pro/real/gate_state", lambda m: gates.append(m.data), 10)
        node.create_subscription(Int32, "/fsm_state", lambda m: fsms.append(m.data), 10)
        node.create_subscription(JointState, "/r1pro/real/fixed/joint_command", lambda m: arms.append(m), 10)
        for side in ("left", "right", "body"):
            node.create_subscription(Pose, f"/{side}_target", lambda m, key=side: poses.update({key:m}), 10)
        for name in ("joint_state_torso", "joint_state_arm_left", "joint_state_arm_right",
                     "position_gripper_left", "position_gripper_right"):
            node.create_subscription(JointState, "/motion_target/target_"+name, sent.append, 10)
        launch("start_real_bridge_18d")
        spin_until(lambda: gates and gates[-1].startswith("HOLD:"), 35., "bridge HOLD without localization")
        if not fault:
            launch("monitor")
        supervisor = launch("start_ocs2_18d")
        spin_until(lambda: arms and fsms and fsms[-1] == 2, 100., "controller HOLD and fixed joint stream")
        # Feedback is already at the home pose, so a dry-run reset can finish.
        vr.need_reset_to_init = True
        spin_until(lambda: gates[-1] == "RESETTING:vr_reset", 3., "exclusive reset in mode2")
        vr.need_reset_to_init = False
        spin_until(lambda: gates[-1] == "HOLD:reset_mode_reentry_required", 4., "reset completed")
        for i in range(2):
            poses.clear()
            vr.control_mode = 0
            spin_until(lambda: gates[-1] == "ACTIVE:ready" and len(poses) == 3 and fsms[-1] == 3,
                       12., "mode0 with fresh 18D session")
            count = len(arms)
            vr.left_position = [-0.3, 1.005 if i == 0 else 1., 0.2]
            spin_until(lambda: len(arms) > count + 35, 3., "streaming joint commands")
            # TopicBasedSystem also exports unused gripper interfaces.
            # Decode the 18 controlled joints by name, exactly as the bridge does.
            frames = [positions_in_name_order(m.name, m.position, MODEL_JOINT_NAMES) for m in arms[count:]]
            assert all(len(v) == 18 for v in frames)
            assert set(arms[-1].name) - set(MODEL_JOINT_NAMES) <= {"left_gripper_joint", "right_gripper_joint"}
            change = max(abs(a-b) for a,b in zip(frames[0], frames[-1]))
            print(f"command ports={len(arms[-1].name)}, OCS2 joints=18, change={change:.6f} rad", flush=True)
            assert change > 1e-6, "new target had no effect on the joint stream"
            assert gates[-1] == "ACTIVE:ready", gates[-1]
            if fault and i == 1:
                break
            vr.control_mode = 2
            spin_until(lambda: gates[-1].startswith("HOLD:") and fsms[-1] == 2, 5., "mode2 pause")
        spin_until(lambda: "[PASS] Real 18D controller is loaded" in
                   (logs / "start_ocs2_18d.log").read_text(), 12., "controller startup checks")
        if not fault:
            assert "[REAL18D]" in (logs / "monitor.log").read_text()
        topics = [name for name, types in node.get_topic_names_and_types()]
        forbidden = [t for t in topics if "chassis" in t or "odom" in t or t in ("/cmd_vel", "/isaac/joint_command", "/isaac/joint_states")]
        assert not forbidden, forbidden
        if fault:
            assert gates[-1] == "ACTIVE:ready" and fsms[-1] == 3
            assert "r1pro_ocs2_emergency_stop_watchdog" in node.get_node_names()
            expected = f"HOLD:hardware_error:torso:w1:{fault}:{TORSO_FAULTS[fault]}"
            controller_pid = int(re.search(
                r"\[ros2_control_node-\d+\]: process started with pid \[(\d+)\]",
                (logs / "start_ocs2_18d.log").read_text()).group(1))
            controller_fd = os.pidfd_open(controller_pid)
            exited = select.poll()
            exited.register(controller_fd, select.POLLIN)
            # The supervisor is expected to exit. Keep checking the bridge itself.
            children.remove(supervisor)
            try:
                started = time.monotonic()
                count = len(arms)
                torso.errors[0].error_code = fault
                torso.errors[0].error_description = [TORSO_FAULTS[fault]]
                spin_until(lambda: gates[-1] == expected and safety[-1:] == ["STOPPED_LATCHED"]
                           and stops == [True], 3., f"torso w1 {fault} latched and stop requested")
                torso.errors[0] = FeedbackStatusDetail(name="w1")
                spin_until(lambda: supervisor.poll() is not None, 8., "OCS2 supervisor exited")
                print(f"supervisor={supervisor.returncode}, exit after {time.monotonic() - started:.3f}s, "
                      f"controller_exited={bool(exited.poll(0))}, commands_delta={len(arms)-count}, "
                      f"publisher_count={node.count_publishers('/r1pro/real/fixed/joint_command')}", flush=True)
                spin_until(lambda: exited.poll(0), 2., "ros2_control_node process exited")
                assert supervisor.returncode == 143, supervisor.returncode
                assert "[OCS2 EMERGENCY STOP]" in (logs / "start_ocs2_18d.log").read_text()
                before = len(gates)
                vr.control_mode = 2
                spin_until(lambda: len(gates) >= before + 20, 3., "bridge still holding in mode2")
                count = len(arms)
                vr.control_mode = 0
                spin_until(lambda: len(gates) >= before + 90, 3., "mode0 cannot resume after cleared fault")
                assert all(g == expected for g in gates[before:])
                assert len(arms) == count and stops == [True] and safety[-1] == "STOPPED_LATCHED"
                spin_until(lambda: not node.count_publishers("/r1pro/real/fixed/joint_command"),
                           33., "DDS removed command publisher")
                print(f"DDS publisher removed after {time.monotonic() - started:.3f}s", flush=True)
                incident, = (logs / "safety").glob("hardware_error_*.jsonl")
                with incident.open() as records:
                    event = json.loads(next(records))["event"]
                    assert event["error_code"] == fault and event["joint"] == "w1"
                    assert json.loads(next(records))["record_type"] == "prefault_sample"
            finally:
                os.close(controller_fd)
                children.append(supervisor)
        assert not sent, "Dry run sent motion"
        print("PASS no chassis endpoints, no outgoing motion", flush=True)
    finally:
        if children and children[0].poll() is None:
            vr.control_mode = 2
            until = time.monotonic() + 0.25
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.02)
        for child in reversed(children):
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(timeout=8)
        node.destroy_node()
        rclpy.shutdown()
    check_reentry((logs / "start_ocs2_18d.log").read_text())
    for log in logs.glob("*.log"):
        assert "Traceback" not in log.read_text(), f"Unexpected node exit in {log}"


if __name__ == "__main__":
    main()
