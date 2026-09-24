import math
import unittest

from r1pro_real_bridge.core import (
    MODEL_JOINT_NAMES,
    ROBOT_ARM_LEFT_NAMES,
    ROBOT_ARM_RIGHT_NAMES,
    ROBOT_TORSO_NAMES,
    FreshnessPolicy,
    JointStepGuard,
    ResetController,
    BaseMotionHysteresis,
    DisconnectButtonController,
    VrPoseFreezeGuard,
    SafetyArbiter,
    TargetReadyDelay,
    OcsRearmGate,
    RESET_JOINT_POSITIONS,
    evaluate_vr_mode,
    select_command_route,
    ramp_positions,
    mode_transition_requires_rearm,
    apply_joint_step_safety,
    apply_body_to_base_translation,
    assemble_model_state,
    evaluate_gate,
    positions_in_name_order,
    split_model_command,
    from_topic_hardware_command,
    to_topic_hardware_state,
    yaw_from_quaternion,
    HardwareBlockageLatch,
    VrHeadMotionTracker,
    vr_freeze_detection_enabled,
    reset_command_seed,
    runtime_stale_requires_stop,
    unsupported_mode_requires_stop,
)
from r1pro_real_bridge.sequential_launch import (
    REAL_STARTUP_SETTLE_SECONDS,
    force_real_wall_clock,
    parse_launch_overrides,
    real_robot_description_remap,
    split_controller_stack,
)


class CoreMappingTests(unittest.TestCase):
    def test_assembles_model_order(self):
        values = assemble_model_state([1, 2, 3, 4], range(10, 17), range(20, 27))
        self.assertEqual(list(values), [1, 2, 3, 4, 10, 11, 12, 13, 14, 15, 16,
                                        20, 21, 22, 23, 24, 25, 26])
        self.assertEqual(len(MODEL_JOINT_NAMES), 18)

    def test_rejects_wrong_feedback_dimension(self):
        with self.assertRaisesRegex(ValueError, "torso.*4"):
            assemble_model_state([1, 2], range(7), range(7))

    def test_splits_and_renames_model_command(self):
        groups = split_model_command(range(18))
        self.assertEqual(groups["torso"].names, ROBOT_TORSO_NAMES)
        self.assertEqual(groups["left"].names, ROBOT_ARM_LEFT_NAMES)
        self.assertEqual(groups["right"].names, ROBOT_ARM_RIGHT_NAMES)
        self.assertEqual(groups["torso"].positions, (0.0, 1.0, 2.0, 3.0))
        self.assertEqual(groups["right"].positions, tuple(float(x) for x in range(11, 18)))

    def test_quaternion_yaw_is_ccw_positive(self):
        half = math.pi / 4.0
        self.assertAlmostEqual(yaw_from_quaternion(0, 0, math.sin(half), math.cos(half)),
                               math.pi / 2.0)

    def test_optional_body_to_base_translation_rotates_with_yaw(self):
        x, y = apply_body_to_base_translation(1.0, 2.0, math.pi / 2.0, 0.046, 0.0)
        self.assertAlmostEqual(x, 1.0, places=9)
        self.assertAlmostEqual(y, 2.046, places=9)

    def test_reorders_named_joint_state(self):
        values = positions_in_name_order(("b", "a"), (2.0, 1.0), ("a", "b"))
        self.assertEqual(values, (1.0, 2.0))

    def test_cancels_existing_isaac_only_right_joint2_flip(self):
        state = list(range(18))
        topic_state = to_topic_hardware_state(state)
        self.assertEqual(topic_state[12], -12.0)
        self.assertEqual(from_topic_hardware_command(topic_state), tuple(float(x) for x in state))


class GateTests(unittest.TestCase):
    def setUp(self):
        self.policy = FreshnessPolicy(state_timeout=0.25, command_timeout=0.15)
        self.fresh_states = {name: 9.9 for name in ("odom", "torso", "left", "right")}
        self.fresh_commands = {name: 9.95 for name in ("joints", "base")}

    def test_active_requires_fsm3_and_all_fresh(self):
        result = evaluate_gate(10.0, self.fresh_states, self.fresh_commands, 3, True,
                               self.policy)
        self.assertEqual(result.state, "ACTIVE")
        self.assertEqual(result.reason, "ready")

    def test_stale_odom_forces_hold(self):
        states = dict(self.fresh_states, odom=9.0)
        result = evaluate_gate(10.0, states, self.fresh_commands, 3, True, self.policy)
        self.assertEqual(result.state, "HOLD")
        self.assertEqual(result.reason, "stale_state:odom")

    def test_disabled_motion_stays_hold(self):
        result = evaluate_gate(10.0, self.fresh_states, self.fresh_commands, 3, False,
                               self.policy)
        self.assertEqual((result.state, result.reason), ("HOLD", "motion_disabled"))

    def test_non_ocs_fsm_is_ready_not_active(self):
        result = evaluate_gate(10.0, self.fresh_states, self.fresh_commands, 2, True,
                               self.policy)
        self.assertEqual((result.state, result.reason), ("READY", "fsm_not_3"))


class HardwareBlockageLatchTests(unittest.TestCase):
    def test_latches_on_vendor_blockage_description(self):
        latch = HardwareBlockageLatch()
        event = latch.observe(
            "torso", "w1", 131072, ["BLOCKAGE_PROTECTION"], 12.5)
        self.assertTrue(latch.latched)
        self.assertEqual(event.component, "torso")
        self.assertEqual(event.joint, "w1")
        self.assertEqual(event.error_code, 131072)

    def test_latches_on_blockage_bit_even_without_description(self):
        latch = HardwareBlockageLatch()
        event = latch.observe("left_arm", "joint4", 131072, [], 2.0)
        self.assertIsNotNone(event)
        self.assertTrue(latch.latched)

    def test_zero_does_not_latch_but_any_nonzero_vendor_error_does(self):
        latch = HardwareBlockageLatch()
        self.assertIsNone(latch.observe("torso", "w1", 0, [], 1.0))
        event = latch.observe("torso", "w1", 4, ["OTHER"], 2.0)
        self.assertIsNotNone(event)
        self.assertTrue(latch.latched)

    def test_latch_is_permanent_for_process_lifetime(self):
        latch = HardwareBlockageLatch()
        first = latch.observe("torso", "w1", 131072,
                              ["BLOCKAGE_PROTECTION"], 1.0)
        second = latch.observe("torso", "w2", 131072,
                               ["BLOCKAGE_PROTECTION"], 2.0)
        self.assertIs(second, first)
        self.assertEqual(latch.event.joint, "w1")


class VrHeadMotionTrackerTests(unittest.TestCase):
    def test_mode_zero_entry_is_zero_delta_then_tracks_position_and_yaw(self):
        tracker = VrHeadMotionTracker()
        first = tracker.update([1.0, 2.0, 3.0], [0.0, 0.0, 0.0, 1.0], 0)
        half = math.radians(10.0) / 2.0
        moved = tracker.update([1.1, 1.8, 3.05],
                               [0.0, 0.0, math.sin(half), math.cos(half)], 0)
        self.assertEqual(first["delta_position"], (0.0, 0.0, 0.0))
        for actual, expected in zip(moved["delta_position"], (0.1, -0.2, 0.05)):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(math.degrees(moved["delta_rpy_rad"][2]), 10.0)

    def test_leaving_and_reentering_mode_zero_reanchors(self):
        tracker = VrHeadMotionTracker()
        tracker.update([0, 0, 0], [0, 0, 0, 1], 0)
        tracker.update([1, 0, 0], [0, 0, 0, 1], 2)
        reentered = tracker.update([2, 0, 0], [0, 0, 0, 1], 0)
        self.assertEqual(reentered["delta_position"], (0.0, 0.0, 0.0))


class JointStepGuardTests(unittest.TestCase):
    def test_accepts_and_commits_step_below_eight_degrees(self):
        guard = JointStepGuard(8.0)
        guard.reset([0.0] * 18)
        candidate = [0.0] * 18
        candidate[4] = math.radians(7.9)
        self.assertIsNone(guard.check(candidate, MODEL_JOINT_NAMES))
        guard.commit(candidate)
        self.assertAlmostEqual(guard.reference[4], candidate[4])

    def test_latches_on_any_step_above_eight_degrees(self):
        guard = JointStepGuard(8.0)
        guard.reset([0.0] * 18)
        candidate = [0.0] * 18
        candidate[12] = math.radians(8.01)
        violation = guard.check(candidate, MODEL_JOINT_NAMES)
        self.assertEqual(violation.joint_name, "right_joint2")
        self.assertGreater(violation.delta_deg, 8.0)
        self.assertTrue(guard.latched)

    def test_exactly_eight_degrees_is_accepted_but_eight_point_one_is_rejected(self):
        guard = JointStepGuard(8.0)
        guard.reset([0.0] * 18)
        edge = [0.0] * 18
        edge[0] = math.radians(8.0)
        self.assertIsNone(guard.check(edge, MODEL_JOINT_NAMES))
        guard.commit(edge)
        over = list(edge)
        over[0] += math.radians(8.1)
        self.assertIsNotNone(guard.check(over, MODEL_JOINT_NAMES))

    def test_every_torso_left_and_right_joint_can_trigger(self):
        for index, expected_name in enumerate(MODEL_JOINT_NAMES):
            with self.subTest(joint=expected_name):
                guard = JointStepGuard(8.0)
                guard.reset([0.0] * 18)
                candidate = [0.0] * 18
                candidate[index] = math.radians(8.1)
                self.assertEqual(
                    guard.check(candidate, MODEL_JOINT_NAMES).joint_name,
                    expected_name)

    def test_latch_rejects_following_safe_frame_until_reset(self):
        guard = JointStepGuard(8.0)
        guard.reset([0.0] * 18)
        bad = [0.0] * 18
        bad[0] = math.radians(9.0)
        guard.check(bad, MODEL_JOINT_NAMES)
        self.assertIsNotNone(guard.check([0.0] * 18, MODEL_JOINT_NAMES))
        guard.reset([0.1] * 18)
        self.assertFalse(guard.latched)
        self.assertIsNone(guard.check([0.1] * 18, MODEL_JOINT_NAMES))

    def test_preview_rejects_unsafe_startup_frame_without_latching(self):
        guard = JointStepGuard(8.0)
        guard.reset([0.0] * 18)
        candidate = [0.0] * 18
        candidate[14] = math.radians(11.0)

        violation = guard.preview(candidate, MODEL_JOINT_NAMES)

        self.assertEqual(violation.joint_name, "right_joint4")
        self.assertFalse(guard.latched)
        self.assertIsNone(guard.violation)

    def test_repeated_fsm3_does_not_unlock_and_leave_then_reenter_uses_measurement(self):
        guard = JointStepGuard(8.0)
        initial = [0.0] * 18
        guard.update_fsm(3, initial)
        bad = [0.0] * 18
        bad[7] = math.radians(8.1)
        guard.check(bad, MODEL_JOINT_NAMES)

        guard.update_fsm(3, [0.2] * 18)
        self.assertTrue(guard.latched)
        guard.update_fsm(2, [0.3] * 18)
        self.assertTrue(guard.latched)
        latest = [0.4] * 18
        self.assertTrue(guard.update_fsm(3, latest))
        self.assertFalse(guard.latched)
        self.assertEqual(guard.reference, tuple(latest))

    def test_latched_decision_zeros_base_and_holds_measured_upper_body(self):
        guard = JointStepGuard(8.0)
        measured = tuple(0.25 + i * 0.01 for i in range(18))
        guard.reset(measured)
        bad = list(measured)
        bad[17] += math.radians(8.1)
        decision = apply_joint_step_safety(
            "ACTIVE", "ready", guard, bad, measured, MODEL_JOINT_NAMES)
        self.assertEqual((decision.state, decision.reason),
                         ("HOLD", "joint_step:right_joint7"))
        self.assertEqual(decision.upper_body_positions, measured)
        self.assertTrue(decision.zero_base)
        safe = apply_joint_step_safety(
            "ACTIVE", "ready", guard, measured, measured, MODEL_JOINT_NAMES)
        self.assertEqual((safe.state, safe.reason),
                         ("HOLD", "joint_step_latched"))
        self.assertEqual(safe.upper_body_positions, measured)
        self.assertTrue(safe.zero_base)


class ResetControllerTests(unittest.TestCase):
    def setUp(self):
        self.reset = ResetController(
            tolerance_deg=2.0, stable_duration_sec=0.5, timeout_sec=15.0)

    def test_only_false_to_true_edge_starts_one_reset(self):
        self.assertFalse(self.reset.update_request(False, 1.0))
        self.assertTrue(self.reset.update_request(True, 2.0))
        self.assertEqual(self.reset.state, "RESETTING")
        self.assertFalse(self.reset.update_request(True, 2.1))

    def test_reset_targets_match_the_official_joint_commands(self):
        self.assertEqual(
            RESET_JOINT_POSITIONS,
            (0.47, -1.12, -1.24, 0.0,
             0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0,
             0.25, 0.0, 0.0, -2.018, 0.0, 0.0, 0.0),
        )

    def test_requires_half_second_continuously_within_two_degrees(self):
        self.reset.update_request(True, 0.0)
        near = list(RESET_JOINT_POSITIONS)
        near[0] += math.radians(1.9)
        self.assertEqual(self.reset.update_progress(near, 0.1), "RESETTING")
        self.assertEqual(self.reset.update_progress(near, 0.59), "RESETTING")
        self.assertEqual(self.reset.update_progress(near, 0.6), "COMPLETE")

    def test_leaving_tolerance_restarts_stability_timer(self):
        self.reset.update_request(True, 0.0)
        self.reset.update_progress(RESET_JOINT_POSITIONS, 0.1)
        outside = list(RESET_JOINT_POSITIONS)
        outside[17] += math.radians(2.1)
        self.assertEqual(self.reset.update_progress(outside, 0.4), "RESETTING")
        self.assertEqual(self.reset.update_progress(RESET_JOINT_POSITIONS, 0.5),
                         "RESETTING")
        self.assertEqual(self.reset.update_progress(RESET_JOINT_POSITIONS, 1.0),
                         "COMPLETE")

    def test_timeout_stops_reset_after_fifteen_seconds(self):
        self.reset.update_request(True, 10.0)
        far = [0.0] * 18
        self.assertEqual(self.reset.update_progress(far, 24.99), "RESETTING")
        self.assertEqual(self.reset.update_progress(far, 25.0), "TIMEOUT")

    def test_timeout_advances_without_a_measured_joint_sample(self):
        self.reset.update_request(True, 10.0)
        self.assertEqual(self.reset.update_time(24.99), "RESETTING")
        self.assertEqual(self.reset.update_time(25.0), "TIMEOUT")

    def test_reset_seed_waits_for_measurement_instead_of_crashing(self):
        self.assertIsNone(reset_command_seed(None))
        measured = tuple(float(index) for index in range(18))
        self.assertEqual(reset_command_seed(measured), measured)

    def test_new_reset_requires_request_to_return_false(self):
        self.reset.update_request(True, 0.0)
        self.reset.update_progress(RESET_JOINT_POSITIONS, 0.1)
        self.reset.update_progress(RESET_JOINT_POSITIONS, 0.6)
        self.assertFalse(self.reset.update_request(True, 0.7))
        self.assertFalse(self.reset.update_request(False, 0.8))
        self.assertTrue(self.reset.update_request(True, 0.9))

    def test_completed_reset_requires_leave_and_reenter_mode_zero(self):
        self.reset.update_mode(0)
        self.reset.update_request(True, 0.0)
        self.reset.update_progress(RESET_JOINT_POSITIONS, 0.1)
        self.reset.update_progress(RESET_JOINT_POSITIONS, 0.6)
        self.assertTrue(self.reset.blocks_ocs)
        self.assertFalse(self.reset.update_mode(0))
        self.assertFalse(self.reset.update_mode(2))
        self.assertTrue(self.reset.update_mode(0))
        self.assertFalse(self.reset.blocks_ocs)

    def test_mode_two_and_missing_mode_block_real_commands(self):
        self.assertEqual(evaluate_vr_mode(None, False).reason, "vr_mode_unavailable")
        self.assertEqual(evaluate_vr_mode(2, False).reason, "vr_mode_2")
        self.assertEqual(evaluate_vr_mode(0, False).reason,
                         "vr_targets_not_ready")
        self.assertEqual(evaluate_vr_mode(0, True).state, "ACTIVE")

    def test_mode_two_routes_only_to_blocked_output(self):
        self.assertEqual(select_command_route(2, False, "IDLE", False, False),
                         "BLOCKED")
        self.assertEqual(select_command_route(0, False, "IDLE", False, False),
                         "BLOCKED")
        self.assertEqual(select_command_route(0, True, "IDLE", False, False),
                         "OCS")
        self.assertEqual(
            select_command_route(0, False, "RESETTING", True, True), "RESET")


class RuntimeSafetyClassificationTests(unittest.TestCase):
    def test_rearming_stale_data_stops_after_system_has_run(self):
        self.assertTrue(runtime_stale_requires_stop(
            True, "REARMING", "stale_state:odom"))

    def test_startup_and_intentional_pause_do_not_turn_stale_into_stop(self):
        self.assertFalse(runtime_stale_requires_stop(
            False, "STARTING", "stale_state:odom"))
        self.assertFalse(runtime_stale_requires_stop(
            True, "PAUSED", "stale_command:joints"))
        self.assertFalse(runtime_stale_requires_stop(
            True, "RESETTING", "stale_state:torso"))

    def test_unsupported_mode_only_stops_after_first_successful_run(self):
        self.assertFalse(unsupported_mode_requires_stop(False, 1))
        self.assertTrue(unsupported_mode_requires_stop(True, 1))
        self.assertFalse(unsupported_mode_requires_stop(True, 0))
        self.assertFalse(unsupported_mode_requires_stop(True, 2))


class TargetReadyDelayTests(unittest.TestCase):
    def test_mode_zero_requires_stable_delay_before_ready(self):
        gate = TargetReadyDelay(0.5)
        self.assertEqual(gate.update(2, 1.0), (False, False))
        self.assertEqual(gate.update(0, 2.0), (True, False))
        self.assertEqual(gate.update(0, 2.49), (False, False))
        self.assertEqual(gate.update(0, 2.5), (False, True))

    def test_leaving_mode_zero_immediately_revokes_ready(self):
        gate = TargetReadyDelay(0.5)
        gate.update(0, 1.0)
        gate.update(0, 1.5)
        self.assertEqual(gate.update(2, 1.51), (False, False))
        self.assertEqual(gate.update(0, 2.0), (True, False))

    def test_reset_requires_a_fresh_mode_zero_settle(self):
        gate = TargetReadyDelay(0.5)
        gate.update(0, 1.0)
        self.assertEqual(gate.update(0, 1.5), (False, True))
        gate.reset()
        self.assertEqual(gate.update(0, 2.0), (True, False))
        self.assertEqual(gate.update(0, 2.5), (False, True))


class DisconnectButtonControllerTests(unittest.TestCase):
    def test_left_rising_edges_toggle_pause_and_resume(self):
        buttons = DisconnectButtonController()
        self.assertEqual(buttons.update(False, False), (False, False, False))
        self.assertEqual(buttons.update(True, False), (True, True, False))
        self.assertEqual(buttons.update(True, False), (True, False, False))
        self.assertEqual(buttons.update(False, False), (True, False, False))
        self.assertEqual(buttons.update(True, False), (False, True, False))

    def test_right_rising_edge_requests_shutdown_once(self):
        buttons = DisconnectButtonController()
        buttons.update(False, False)
        self.assertEqual(buttons.update(False, True), (False, False, True))
        self.assertEqual(buttons.update(False, True), (False, False, False))

    def test_right_has_priority_when_both_buttons_rise(self):
        buttons = DisconnectButtonController()
        buttons.update(False, False)
        self.assertEqual(buttons.update(True, True), (False, False, True))

    def test_edges_outside_mode_zero_are_observed_but_ignored(self):
        buttons = DisconnectButtonController()
        self.assertEqual(
            buttons.update(True, True, enabled=False), (False, False, False))
        self.assertEqual(buttons.update(True, True), (False, False, False))
        buttons.update(False, False, enabled=False)
        self.assertEqual(buttons.update(True, False), (True, True, False))


class VrPoseFreezeGuardTests(unittest.TestCase):
    def setUp(self):
        self.guard = VrPoseFreezeGuard()
        self.head = (0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0)
        self.left = (1.1, 1.2, 1.3, 0.1, 0.2, 0.3, 0.9)
        self.right = (2.1, 2.2, 2.3, 0.2, 0.3, 0.4, 0.8)

    def test_first_frame_only_initializes_reference(self):
        self.assertIsNone(self.guard.observe(self.head, self.left, self.right))

    def test_repeated_valid_stationary_poses_never_trigger(self):
        for _ in range(10):
            self.assertIsNone(
                self.guard.observe(self.head, self.left, self.right))

    def test_both_invalid_hand_sentinels_trigger_on_third_frame(self):
        invalid_hand = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        self.assertIsNone(
            self.guard.observe(self.head, invalid_hand, invalid_hand))
        self.assertIsNone(self.guard.observe(self.head, self.left, self.right))
        self.assertIsNone(
            self.guard.observe(self.head, invalid_hand, invalid_hand))
        self.assertIsNone(
            self.guard.observe(self.head, invalid_hand, invalid_hand))
        event = self.guard.observe(self.head, invalid_hand, invalid_hand)
        self.assertEqual(event.source, "left_controller+right_controller")
        self.assertEqual(event.pose, invalid_hand + invalid_hand)

    def test_one_valid_hand_prevents_trigger(self):
        invalid_hand = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        for _ in range(5):
            self.assertIsNone(
                self.guard.observe(self.head, invalid_hand, self.right))

    def test_valid_frame_resets_invalid_sentinel_counter(self):
        invalid_hand = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        self.guard.observe(self.head, invalid_hand, invalid_hand)
        self.guard.observe(self.head, invalid_hand, invalid_hand)
        self.guard.observe(self.head, self.left, self.right)
        self.assertIsNone(
            self.guard.observe(self.head, invalid_hand, invalid_hand))
        self.assertIsNone(
            self.guard.observe(self.head, invalid_hand, invalid_hand))
        self.assertIsNotNone(
            self.guard.observe(self.head, invalid_hand, invalid_hand))

    def test_any_float_change_prevents_trigger(self):
        self.guard.observe(self.head, self.left, self.right)
        self.assertIsNone(self.guard.observe(
            (0.100001,) + self.head[1:],
            (1.100001,) + self.left[1:],
            (2.100001,) + self.right[1:]))

    def test_reset_forgets_previous_frame(self):
        self.guard.observe(self.head, self.left, self.right)
        self.guard.reset()
        self.assertIsNone(self.guard.observe(self.head, self.left, self.right))

    def test_detection_only_runs_after_mode_zero_targets_are_ready(self):
        self.assertFalse(vr_freeze_detection_enabled(0, False, False, False))
        self.assertFalse(vr_freeze_detection_enabled(2, True, False, False))
        self.assertFalse(vr_freeze_detection_enabled(0, True, True, False))
        self.assertFalse(vr_freeze_detection_enabled(0, True, False, True))
        self.assertTrue(vr_freeze_detection_enabled(0, True, False, False))


class SafetyArbiterTests(unittest.TestCase):
    def test_left_pause_resumes_only_to_rearming(self):
        arbiter = SafetyArbiter()
        arbiter.mark_running()
        self.assertEqual(
            arbiter.request_pause("left_disconnect").state, "PAUSED")
        decision = arbiter.request_resume("left_disconnect")
        self.assertEqual(decision.state, "REARMING")
        self.assertEqual(arbiter.state, "REARMING")

    def test_mode_two_requires_mode_zero_resume(self):
        arbiter = SafetyArbiter()
        arbiter.mark_running()
        arbiter.request_pause("vr_mode_2")
        arbiter.request_pause("left_disconnect")
        self.assertEqual(arbiter.reason, "vr_mode_2")
        self.assertEqual(
            arbiter.request_resume("left_disconnect").state, "PAUSED")
        self.assertEqual(
            arbiter.request_resume("vr_mode_0").state, "REARMING")

    def test_stop_is_permanent_and_preserves_first_reason(self):
        arbiter = SafetyArbiter()
        arbiter.mark_running()
        first = arbiter.request_stop("joint_step:left_joint1")
        second = arbiter.request_stop("hardware_error:torso:w1")
        self.assertTrue(first.entered_stop)
        self.assertFalse(second.entered_stop)
        self.assertEqual(arbiter.reason, "joint_step:left_joint1")
        self.assertEqual(
            arbiter.request_resume("left_disconnect").state,
            "STOPPED_LATCHED")
        self.assertEqual(arbiter.mark_running().state, "STOPPED_LATCHED")

    def test_stop_overrides_paused_and_rearming(self):
        arbiter = SafetyArbiter()
        arbiter.mark_running()
        arbiter.request_pause("left_disconnect")
        self.assertTrue(arbiter.request_stop("fault").entered_stop)
        self.assertEqual(arbiter.state, "STOPPED_LATCHED")

    def test_normal_workflow_states_are_not_stops(self):
        arbiter = SafetyArbiter()
        self.assertEqual(arbiter.state, "STARTING")
        self.assertEqual(arbiter.begin_reset().state, "RESETTING")
        self.assertEqual(
            arbiter.request_pause("vr_mode_2").state, "RESETTING")
        self.assertFalse(arbiter.stopped)
        self.assertEqual(arbiter.begin_rearm().state, "REARMING")


class BaseMotionHysteresisTests(unittest.TestCase):
    def setUp(self):
        self.filter = BaseMotionHysteresis(
            release_linear_mps=0.04,
            release_angular_rps=0.08,
            release_duration_sec=0.10,
            stop_linear_mps=0.02,
            stop_angular_rps=0.04,
            stop_duration_sec=0.15,
        )

    def test_near_zero_and_direction_flips_remain_exactly_zero(self):
        self.assertEqual(self.filter.update(0.019, 0.0, 0.0, 0.0),
                         (0.0, 0.0, 0.0))
        self.assertEqual(self.filter.update(-0.019, 0.0, 0.0, 0.2),
                         (0.0, 0.0, 0.0))
        self.assertEqual(self.filter.state, "STOPPED")

    def test_short_release_spike_does_not_move_base(self):
        self.assertEqual(self.filter.update(0.05, 0.0, 0.0, 0.0),
                         (0.0, 0.0, 0.0))
        self.assertEqual(self.filter.update(0.01, 0.0, 0.0, 0.05),
                         (0.0, 0.0, 0.0))
        self.assertEqual(self.filter.update(0.05, 0.0, 0.0, 0.11),
                         (0.0, 0.0, 0.0))

    def test_sustained_translation_releases_after_one_tenth_second(self):
        self.filter.update(0.05, 0.0, 0.0, 1.0)
        self.assertEqual(self.filter.update(0.05, 0.0, 0.0, 1.09),
                         (0.0, 0.0, 0.0))
        self.assertEqual(self.filter.update(0.05, 0.0, 0.0, 1.10),
                         (0.05, 0.0, 0.0))
        self.assertEqual(self.filter.state, "MOVING")

    def test_sustained_rotation_can_release_independently(self):
        self.filter.update(0.0, 0.0, 0.09, 1.0)
        self.assertEqual(self.filter.update(0.0, 0.0, 0.09, 1.10),
                         (0.0, 0.0, 0.09))

    def test_moving_state_stops_only_after_low_speed_is_sustained(self):
        self.filter.update(0.05, 0.0, 0.0, 1.0)
        self.filter.update(0.05, 0.0, 0.0, 1.10)
        self.assertEqual(self.filter.update(0.01, 0.0, 0.0, 1.20),
                         (0.0, 0.0, 0.0))
        self.assertEqual(self.filter.update(-0.01, 0.0, 0.0, 1.34),
                         (0.0, 0.0, 0.0))
        self.assertEqual(self.filter.update(0.01, 0.0, 0.0, 1.35),
                         (0.0, 0.0, 0.0))
        self.assertEqual(self.filter.state, "STOPPED")

    def test_force_stop_clears_pending_and_moving_state(self):
        self.filter.update(0.05, 0.0, 0.0, 1.0)
        self.filter.update(0.05, 0.0, 0.0, 1.10)
        self.filter.force_stop()
        self.assertEqual(self.filter.state, "STOPPED")
        self.assertEqual(self.filter.update(0.05, 0.0, 0.0, 2.0),
                         (0.0, 0.0, 0.0))

class ResetMotionTests(unittest.TestCase):
    def test_reset_target_is_ramped_at_configured_speed(self):
        current = [0.0] * 18
        target = [math.radians(10.0)] * 18
        result = ramp_positions(current, target, math.radians(20.0), 0.1)
        for value in result:
            self.assertAlmostEqual(value, math.radians(2.0))

    def test_ramp_does_not_overshoot_short_remaining_distance(self):
        result = ramp_positions([0.0] * 18, [0.01] * 18, 1.0, 0.1)
        self.assertEqual(result, (0.01,) * 18)

    def test_ocs_rearm_requires_hold_then_new_fsm3_and_safe_command(self):
        gate = OcsRearmGate(0.5)
        gate.begin()
        self.assertTrue(gate.blocks_commands)
        self.assertEqual(gate.desired_fsm(False, True), 2)
        gate.observe_fsm(3, 1.0)  # stale pre-reset state cannot satisfy rearm
        self.assertFalse(gate.update(2.0))
        gate.observe_fsm(2, 2.1)
        self.assertEqual(gate.desired_fsm(True, False), 3)
        gate.observe_fsm(3, 3.0)
        self.assertFalse(gate.update(3.01, initial_command_safe=False))
        self.assertTrue(gate.update(3.01, initial_command_safe=True))
        self.assertFalse(gate.blocks_commands)

    def test_zero_settle_rearm_opens_on_first_safe_fresh_command(self):
        gate = OcsRearmGate(0.0)
        gate.begin(current_fsm=2, now=1.0)
        gate.observe_fsm(3, 2.0)
        self.assertFalse(gate.update(2.0, initial_command_safe=False))
        self.assertTrue(gate.update(2.01, initial_command_safe=True))

    def test_rearm_accepts_already_observed_hold_at_mode_boundary(self):
        gate = OcsRearmGate(0.5)
        gate.begin(current_fsm=2, now=4.0)
        self.assertTrue(gate.hold_observed)
        self.assertEqual(gate.desired_fsm(True, False), 3)

    def test_every_real_vr_mode_transition_requires_fresh_ocs_session(self):
        self.assertTrue(mode_transition_requires_rearm(None, 2))
        self.assertFalse(mode_transition_requires_rearm(2, 2))
        self.assertTrue(mode_transition_requires_rearm(2, 0))
        self.assertTrue(mode_transition_requires_rearm(0, 2))


class SequentialLaunchTests(unittest.TestCase):
    def test_real_stack_uses_isolated_robot_description_topic(self):
        self.assertEqual(
            real_robot_description_remap(),
            (
                ("/robot_description", "/r1pro/ocs2/robot_description"),
                ("/controller_manager/robot_description",
                 "/r1pro/real/control_robot_description"),
            ),
        )

    def test_real_stack_allows_dds_discovery_before_spawning_controllers(self):
        self.assertGreaterEqual(REAL_STARTUP_SETTLE_SECONDS, 1.0)

    def test_real_wrapper_forces_wall_clock_without_changing_hardware_backend(self):
        class Context:
            use_sim_time = True
            hardware = "isaac"

        context = force_real_wall_clock(Context())
        self.assertFalse(context.use_sim_time)
        self.assertEqual(context.hardware, "isaac")

    def test_launch_overrides_are_parsed_for_launch_configurations(self):
        self.assertEqual(
            parse_launch_overrides([
                "robot:=galaxea_r1pro",
                "hardware:=isaac",
                "enable_body:=false",
            ]),
            (("robot", "galaxea_r1pro"),
             ("hardware", "isaac"),
             ("enable_body", "false")),
        )

    def test_malformed_launch_override_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "name:=value"):
            parse_launch_overrides(["robot=galaxea_r1pro"])

    def test_joint_state_spawner_is_removed_from_parallel_stack(self):
        base_nodes, joint_state_spawner = split_controller_stack(
            ["robot_state_publisher", "controller_manager", "joint_state_spawner"])
        self.assertEqual(base_nodes, ["robot_state_publisher", "controller_manager"])
        self.assertEqual(joint_state_spawner, "joint_state_spawner")

    def test_missing_joint_state_spawner_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "joint_state_broadcaster"):
            split_controller_stack([])


if __name__ == "__main__":
    unittest.main()
