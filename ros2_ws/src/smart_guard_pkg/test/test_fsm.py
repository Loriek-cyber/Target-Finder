"""Unit tests for the pure Python SmartGuardFSM logic (PC-side dual-ESP32 architecture)."""

import pytest

from smart_guard_pkg.fsm import (
    ChassisStatus,
    FsmConfig,
    GuardState,
    MODE_AUTO,
    MODE_STANDBY,
    PRESENCE_MOVING,
    PRESENCE_NONE,
    PRESENCE_STATIC,
    PRESENCE_UNKNOWN,
    RadarReading,
    SmartGuardFSM,
    TREND_APPROACHING,
    TREND_MOVING_AWAY,
    TREND_NONE,
)
from smart_guard_pkg.simulator_logic import evaluate_scripted_scenario


def test_search_rotates_in_place_oscillates_and_respects_ir():
    cfg = FsmConfig(
        search_angular_speed=0.60,
        search_sweep_period_sec=5.0,
        search_default_direction=1,
        ir_avoid_angular_speed=0.90,
    )
    fsm = SmartGuardFSM(cfg)

    # First sweep phase: CCW (+0.60 rad/s), linear_x == 0.0
    out0 = fsm.update(RadarReading(presence_state=PRESENCE_NONE), 1.0)
    assert out0.state == GuardState.SEARCH
    assert out0.cmd.linear_x == pytest.approx(0.0)
    assert out0.cmd.linear_y == pytest.approx(0.0)
    assert out0.cmd.angular_z == pytest.approx(0.60)
    assert out0.search_direction == 1
    assert not out0.watchdog_active

    # After sweep period (1.0 + 5.1 = 6.1s): reverses to CW (-0.60 rad/s)
    out_rev = fsm.update(RadarReading(presence_state=PRESENCE_NONE), 6.1)
    assert out_rev.state == GuardState.SEARCH
    assert out_rev.cmd.linear_x == pytest.approx(0.0)
    assert out_rev.cmd.angular_z == pytest.approx(-0.60)
    assert out_rev.search_direction == -1

    # IR obstacle during SEARCH still rotates safely in place at ir_avoid_angular_speed
    out_ir = fsm.update(
        RadarReading(presence_state=PRESENCE_NONE),
        6.2,
        chassis=ChassisStatus(ir_obstacle=True),
    )
    assert out_ir.state == GuardState.SEARCH
    assert out_ir.cmd.linear_x == pytest.approx(0.0)
    assert abs(out_ir.cmd.angular_z) == pytest.approx(0.90)
    assert out_ir.reason == "search_ir_obstacle_rotate"


def test_search_remembers_most_probable_direction():
    cfg = FsmConfig(
        search_angular_speed=0.55,
        search_sweep_period_sec=4.0,
        search_default_direction=1,
        follow_oscillation_amplitude=0.30,
        follow_oscillation_freq_hz=0.50,
    )
    fsm = SmartGuardFSM(cfg)

    # Start searching CCW (+1) at t=0.0, flips to CW (-1) at t=4.5
    fsm.update(RadarReading(presence_state=PRESENCE_NONE), 0.0)
    out_cw = fsm.update(RadarReading(presence_state=PRESENCE_NONE), 4.5)
    assert out_cw.cmd.angular_z < 0.0
    assert out_cw.search_direction == -1

    # Acquire moving human while sweeping CW (-1) -> probable dir remembered as -1
    out_lock = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=20.0), 4.6
    )
    assert out_lock.state == GuardState.TARGET_LOCK
    assert fsm.probable_search_direction == -1

    # Immediately lose target -> SEARCH rotates CW (-1) first!
    out_reacquire = fsm.update(RadarReading(presence_state=PRESENCE_NONE), 4.7)
    assert out_reacquire.state == GuardState.SEARCH
    assert out_reacquire.cmd.angular_z == pytest.approx(-0.55)
    assert out_reacquire.search_direction == -1

    # Re-acquire and oscillate to positive angular_z (+0.30 at dt=0.5s with freq=0.5 Hz)
    fsm.update(RadarReading(presence_state=PRESENCE_MOVING, body_sign=20.0), 10.0)
    out_left = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=20.0), 10.5
    )
    assert out_left.cmd.angular_z > 0.0
    assert fsm.probable_search_direction == 1

    # Lose target while last seen on left -> SEARCH rotates CCW (+1) first!
    out_search_left = fsm.update(RadarReading(presence_state=PRESENCE_NONE), 10.6)
    assert out_search_left.state == GuardState.SEARCH
    assert out_search_left.cmd.angular_z == pytest.approx(0.55)
    assert out_search_left.search_direction == 1


def test_target_lock_velocity_modulation_and_oscillation():
    cfg = FsmConfig(
        follow_min_linear_speed=0.12,
        follow_max_linear_speed=0.45,
        follow_oscillation_amplitude=0.30,
        follow_oscillation_freq_hz=0.50,
        proximity_body_sign_threshold=55.0,
    )
    fsm = SmartGuardFSM(cfg)

    out_low = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=10.0, proximity_trend=TREND_NONE),
        10.0,
    )
    assert out_low.state == GuardState.TARGET_LOCK
    assert out_low.cmd.linear_x > 0.0
    assert out_low.cmd.angular_z == pytest.approx(0.0, abs=1e-6)

    # At t = 10.5s with freq = 0.5 Hz, sin(2*pi*0.5*0.5) = 1.0
    out_osc = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=10.0, proximity_trend=TREND_NONE),
        10.5,
    )
    assert out_osc.cmd.angular_z == pytest.approx(0.30, abs=1e-5)

    # Higher body_sign (closer human) slows down compared to lower body_sign
    out_high = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=45.0, proximity_trend=TREND_NONE),
        11.0,
    )
    assert out_high.state == GuardState.TARGET_LOCK
    assert out_high.cmd.linear_x < out_low.cmd.linear_x

    # Moving away commands higher speed than approaching at identical body_sign
    out_away = fsm.update(
        RadarReading(
            presence_state=PRESENCE_MOVING,
            body_sign=25.0,
            proximity_trend=TREND_MOVING_AWAY,
        ),
        11.2,
    )
    out_app = fsm.update(
        RadarReading(
            presence_state=PRESENCE_MOVING,
            body_sign=25.0,
            proximity_trend=TREND_APPROACHING,
        ),
        11.4,
    )
    assert out_away.cmd.linear_x > out_app.cmd.linear_x

    # Optional oscillation disabled when amplitude == 0
    fsm_no_osc = SmartGuardFSM(FsmConfig(follow_oscillation_amplitude=0.0))
    fsm_no_osc.update(
        RadarReading(
            presence_state=PRESENCE_MOVING,
            body_sign=25.0,
            proximity_trend=TREND_APPROACHING,
        ),
        1.0,
    )
    out_no_osc = fsm_no_osc.update(
        RadarReading(
            presence_state=PRESENCE_MOVING,
            body_sign=25.0,
            proximity_trend=TREND_APPROACHING,
        ),
        1.5,
    )
    assert out_no_osc.cmd.angular_z == pytest.approx(0.0)


def test_static_human_and_verified_vitals_drive_forward():
    cfg = FsmConfig(
        static_approach_linear_speed=0.18,
        static_timeout_sec=10.0,
    )
    fsm = SmartGuardFSM(cfg)

    # Stationary human spotted from SEARCH -> drives forward slowly (TARGET_LOCK)
    out_static = fsm.update(
        RadarReading(
            presence_state=PRESENCE_STATIC,
            body_sign=2.0,
            heart_rate_bpm=72,
            breathing_rate_rpm=15,
        ),
        1.0,
    )
    assert out_static.state == GuardState.TARGET_LOCK
    assert out_static.cmd.linear_x > 0.0
    assert out_static.cmd.linear_x <= cfg.static_approach_linear_speed + 1e-6
    assert out_static.human_detected
    assert out_static.vitals_verified

    # Verified vital signs even when presence_state is UNKNOWN -> still detected as human
    fsm2 = SmartGuardFSM(cfg)
    out_vitals = fsm2.update(
        RadarReading(
            presence_state=PRESENCE_UNKNOWN,
            body_sign=1.0,
            heart_rate_bpm=75,
            breathing_rate_rpm=16,
        ),
        1.0,
    )
    assert out_vitals.state == GuardState.TARGET_LOCK
    assert out_vitals.cmd.linear_x > 0.0
    assert out_vitals.vitals_verified
    assert out_vitals.reason == "target_lock_follow_vitals"


def test_hold_distance_hysteresis_and_evade():
    cfg = FsmConfig(
        proximity_body_sign_threshold=55.0,
        release_hold_body_sign_threshold=40.0,
        evade_body_sign_threshold=80.0,
        evade_linear_speed=-0.18,
    )
    fsm = SmartGuardFSM(cfg)

    assert (
        fsm.update(
            RadarReading(
                presence_state=PRESENCE_MOVING,
                body_sign=30.0,
                proximity_trend=TREND_APPROACHING,
            ),
            1.0,
        ).state
        == GuardState.TARGET_LOCK
    )

    # Enter HOLD_DISTANCE at body_sign >= 55.0
    out_hold = fsm.update(
        RadarReading(
            presence_state=PRESENCE_MOVING,
            body_sign=60.0,
            proximity_trend=TREND_APPROACHING,
        ),
        1.2,
    )
    assert out_hold.state == GuardState.HOLD_DISTANCE
    assert out_hold.cmd.linear_x == pytest.approx(0.0)
    assert out_hold.cmd.angular_z == pytest.approx(0.0)

    # Stay in HOLD_DISTANCE while above release threshold (40.0)
    out_hyst = fsm.update(
        RadarReading(
            presence_state=PRESENCE_MOVING,
            body_sign=45.0,
            proximity_trend=TREND_NONE,
        ),
        1.4,
    )
    assert out_hyst.state == GuardState.HOLD_DISTANCE

    # Drop below release threshold -> resume TARGET_LOCK
    out_resume = fsm.update(
        RadarReading(
            presence_state=PRESENCE_MOVING,
            body_sign=35.0,
            proximity_trend=TREND_NONE,
        ),
        1.6,
    )
    assert out_resume.state == GuardState.TARGET_LOCK

    # Evade on very high approaching body_sign
    out_evade_sign = fsm.update(
        RadarReading(
            presence_state=PRESENCE_MOVING,
            body_sign=85.0,
            proximity_trend=TREND_APPROACHING,
        ),
        1.8,
    )
    assert out_evade_sign.state == GuardState.EVADE
    assert out_evade_sign.cmd.linear_x == pytest.approx(-0.18)

    # Evade on IR obstacle from chassis during active tracking
    fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=25.0),
        2.0,
        chassis=ChassisStatus(ir_obstacle=False),
    )
    out_evade_ir = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=25.0),
        2.2,
        chassis=ChassisStatus(ir_obstacle=True),
    )
    assert out_evade_ir.state == GuardState.EVADE
    assert out_evade_ir.cmd.linear_x == pytest.approx(-0.18)
    assert out_evade_ir.reason == "evade_ir_obstacle"


def test_static_alert_transition_timeout_and_reset():
    cfg = FsmConfig(static_timeout_sec=10.0, sensor_watchdog_timeout_sec=2.0)
    fsm = SmartGuardFSM(cfg)

    # Human approaches to close range (HOLD_DISTANCE), then becomes static
    assert (
        fsm.update(
            RadarReading(
                presence_state=PRESENCE_MOVING,
                body_sign=62.0,
                proximity_trend=TREND_APPROACHING,
            ),
            0.0,
        ).state
        == GuardState.HOLD_DISTANCE
    )
    out_s0 = fsm.update(
        RadarReading(presence_state=PRESENCE_STATIC, body_sign=2.0), 1.0
    )
    assert out_s0.state == GuardState.HOLD_DISTANCE
    assert not out_s0.alert_active
    assert out_s0.cmd.linear_x == pytest.approx(0.0)

    # Just before timeout (elapsed = 9.9s)
    out_before = fsm.update(
        RadarReading(presence_state=PRESENCE_STATIC, body_sign=1.5), 10.9
    )
    assert out_before.state == GuardState.HOLD_DISTANCE
    assert not out_before.alert_active
    assert out_before.static_elapsed_sec == pytest.approx(9.9)

    # At timeout (elapsed = 10.0s) -> STATIC_ALERT
    out_alert = fsm.update(
        RadarReading(presence_state=PRESENCE_STATIC, body_sign=1.5), 11.0
    )
    assert out_alert.state == GuardState.STATIC_ALERT
    assert out_alert.alert_active
    assert out_alert.cmd.linear_x == pytest.approx(0.0)
    assert out_alert.cmd.angular_z == pytest.approx(0.0)

    # Moving again cancels alert and returns to TARGET_LOCK
    out_move = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=25.0), 11.5
    )
    assert out_move.state == GuardState.TARGET_LOCK
    assert not out_move.alert_active

    # Re-entering static must require a full 10s again (timer was reset)
    fsm.update(RadarReading(presence_state=PRESENCE_STATIC, body_sign=1.5), 12.0)
    out_early = fsm.update(
        RadarReading(presence_state=PRESENCE_STATIC, body_sign=1.5), 17.0
    )
    assert not out_early.alert_active


@pytest.mark.parametrize(
    "setup_reading",
    [
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=25.0, proximity_trend=TREND_APPROACHING),
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=62.0, proximity_trend=TREND_APPROACHING),
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=88.0, proximity_trend=TREND_APPROACHING),
    ],
)
def test_return_to_search_on_presence_none(setup_reading):
    # Immediate return (target_lost_timeout_sec = 0.0)
    fsm = SmartGuardFSM(FsmConfig(target_lost_timeout_sec=0.0))
    fsm.update(setup_reading, 1.0)
    out = fsm.update(RadarReading(presence_state=PRESENCE_NONE), 2.0)
    assert out.state == GuardState.SEARCH
    assert out.cmd.linear_x == pytest.approx(0.0)
    assert abs(out.cmd.angular_z) == pytest.approx(fsm.config.search_angular_speed)

    # Delayed return (target_lost_timeout_sec = 1.5s)
    fsm_delayed = SmartGuardFSM(FsmConfig(target_lost_timeout_sec=1.5))
    fsm_delayed.update(setup_reading, 1.0)
    out_wait = fsm_delayed.update(RadarReading(presence_state=PRESENCE_NONE), 2.0)
    assert out_wait.state != GuardState.SEARCH
    assert out_wait.cmd.linear_x == pytest.approx(0.0)
    assert out_wait.cmd.angular_z == pytest.approx(0.0)
    out_done = fsm_delayed.update(RadarReading(presence_state=PRESENCE_NONE), 3.6)
    assert out_done.state == GuardState.SEARCH
    assert abs(out_done.cmd.angular_z) == pytest.approx(fsm_delayed.config.search_angular_speed)


def test_sensor_watchdog_offline_and_chassis_safety_gates():
    fsm = SmartGuardFSM(FsmConfig(sensor_watchdog_timeout_sec=1.0))

    # Before any message arrives
    init_out = fsm.tick(0.5)
    assert init_out.watchdog_active
    assert init_out.cmd.linear_x == pytest.approx(0.0)
    assert init_out.cmd.angular_z == pytest.approx(0.0)

    # Fresh update clears watchdog
    active_out = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=25.0), 1.0
    )
    assert not active_out.watchdog_active
    assert active_out.cmd.linear_x > 0.0

    # Past timeout -> stops robot
    tick_expired = fsm.tick(2.1)
    assert tick_expired.watchdog_active
    assert tick_expired.cmd.linear_x == pytest.approx(0.0)
    assert tick_expired.cmd.angular_z == pytest.approx(0.0)

    # Radar sensor offline -> stops robot
    offline_out = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=25.0, sensor_online=False),
        2.2,
    )
    assert offline_out.watchdog_active
    assert offline_out.reason == "radar_sensor_offline"
    assert offline_out.cmd.linear_x == pytest.approx(0.0)

    # Chassis E-STOP -> stops robot
    estop_out = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=25.0, sensor_online=True),
        2.3,
        chassis=ChassisStatus(estop_active=True, motors_enabled=False),
    )
    assert estop_out.reason == "chassis_estop_active"
    assert estop_out.cmd.linear_x == pytest.approx(0.0)
    assert estop_out.cmd.angular_z == pytest.approx(0.0)

    # Chassis STANDBY -> stops robot
    standby_out = fsm.update(
        RadarReading(presence_state=PRESENCE_MOVING, body_sign=25.0, sensor_online=True),
        2.4,
        chassis=ChassisStatus(estop_active=False, motors_enabled=True, robot_mode=MODE_STANDBY),
    )
    assert standby_out.reason == "chassis_standby_mode"
    assert standby_out.cmd.linear_x == pytest.approx(0.0)

    # Back to AUTO -> resumes normal control
    resumed = fsm.update(
        RadarReading(presence_state=PRESENCE_NONE, sensor_online=True),
        2.5,
        chassis=ChassisStatus(estop_active=False, motors_enabled=True, robot_mode=MODE_AUTO),
    )
    assert resumed.state == GuardState.SEARCH
    assert abs(resumed.cmd.angular_z) == pytest.approx(fsm.config.search_angular_speed)


def test_scripted_scenario_end_to_end_transitions():
    fsm = SmartGuardFSM(FsmConfig(static_timeout_sec=10.0, sensor_watchdog_timeout_sec=1.5))
    observed_states = []
    ir_rotate_seen = False

    for step in range(350):  # 0.0s .. 34.9s at 10 Hz
        t = step * 0.1
        sample, phase, _, _ = evaluate_scripted_scenario(t, loop=False)
        out = fsm.update(sample.radar, t, chassis=sample.chassis)
        if not observed_states or observed_states[-1] != out.state:
            observed_states.append(out.state)
        if phase == "ir_obstacle":
            assert out.state == GuardState.SEARCH
            assert out.cmd.linear_x == pytest.approx(0.0)
            assert abs(out.cmd.angular_z) == pytest.approx(fsm.config.ir_avoid_angular_speed)
            ir_rotate_seen = True

    assert ir_rotate_seen
    assert observed_states == [
        GuardState.SEARCH,
        GuardState.TARGET_LOCK,
        GuardState.HOLD_DISTANCE,
        GuardState.EVADE,
        GuardState.HOLD_DISTANCE,
        GuardState.STATIC_ALERT,
        GuardState.SEARCH,
    ]
