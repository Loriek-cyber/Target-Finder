"""Unit tests for the pure Python SmartGuardFSM logic."""

import pytest

from smart_guard_pkg.fsm import (
    DIR_APPROACHING,
    DIR_MOVING_AWAY,
    DIR_NONE,
    FsmConfig,
    GuardState,
    PRESENCE_MOVING,
    PRESENCE_NONE,
    PRESENCE_STATIC,
    RadarReading,
    SmartGuardFSM,
)
from smart_guard_pkg.simulator_logic import evaluate_scripted_scenario


def test_patrol_free_and_ir_avoidance():
    cfg = FsmConfig(patrol_linear_speed=0.22, ir_avoid_angular_speed=0.85)
    fsm = SmartGuardFSM(cfg)

    out_clear = fsm.update(RadarReading(PRESENCE_NONE, 0, DIR_NONE, False), 1.0)
    assert out_clear.state == GuardState.PATROL
    assert out_clear.cmd.linear_x == pytest.approx(0.22)
    assert out_clear.cmd.angular_z == pytest.approx(0.0)
    assert not out_clear.watchdog_active

    out_ir = fsm.update(RadarReading(PRESENCE_NONE, 0, DIR_NONE, True), 1.1)
    assert out_ir.state == GuardState.PATROL
    assert out_ir.cmd.linear_x == pytest.approx(0.0)
    assert out_ir.cmd.angular_z == pytest.approx(0.85)
    assert out_ir.reason == "ir_obstacle_avoidance"


def test_target_lock_velocity_modulation_and_oscillation():
    cfg = FsmConfig(
        follow_min_linear_speed=0.12,
        follow_max_linear_speed=0.45,
        follow_oscillation_amplitude=0.30,
        follow_oscillation_freq_hz=0.50,
        proximity_energy_threshold=75,
    )
    fsm = SmartGuardFSM(cfg)

    out_low = fsm.update(RadarReading(PRESENCE_MOVING, 20, DIR_NONE, False), 10.0)
    assert out_low.state == GuardState.TARGET_LOCK
    assert out_low.cmd.angular_z == pytest.approx(0.0, abs=1e-6)

    # At t = 10.5s with freq = 0.5 Hz, sin(2*pi*0.5*0.5) = sin(pi/2) = 1.0
    out_osc = fsm.update(RadarReading(PRESENCE_MOVING, 20, DIR_NONE, False), 10.5)
    assert out_osc.cmd.angular_z == pytest.approx(0.30, abs=1e-5)

    # Higher energy slows down compared to lower energy
    out_high = fsm.update(RadarReading(PRESENCE_MOVING, 65, DIR_NONE, False), 11.0)
    assert out_high.state == GuardState.TARGET_LOCK
    assert out_high.cmd.linear_x < out_low.cmd.linear_x

    # Moving away commands higher speed than approaching at identical energy
    out_away = fsm.update(RadarReading(PRESENCE_MOVING, 40, DIR_MOVING_AWAY, False), 11.2)
    out_app = fsm.update(RadarReading(PRESENCE_MOVING, 40, DIR_APPROACHING, False), 11.4)
    assert out_away.cmd.linear_x > out_app.cmd.linear_x

    # Optional oscillation disabled when amplitude == 0
    fsm_no_osc = SmartGuardFSM(FsmConfig(follow_oscillation_amplitude=0.0))
    fsm_no_osc.update(RadarReading(PRESENCE_MOVING, 35, DIR_APPROACHING, False), 1.0)
    out_no_osc = fsm_no_osc.update(
        RadarReading(PRESENCE_MOVING, 35, DIR_APPROACHING, False), 1.5
    )
    assert out_no_osc.cmd.angular_z == pytest.approx(0.0)


def test_hold_distance_hysteresis_and_evade():
    cfg = FsmConfig(
        proximity_energy_threshold=75,
        release_hold_energy_threshold=60,
        evade_energy_threshold=88,
        evade_linear_speed=-0.18,
    )
    fsm = SmartGuardFSM(cfg)

    assert fsm.update(RadarReading(PRESENCE_MOVING, 50, DIR_APPROACHING, False), 1.0).state == GuardState.TARGET_LOCK

    # Enter HOLD_DISTANCE at >= 75
    out_hold = fsm.update(RadarReading(PRESENCE_MOVING, 78, DIR_APPROACHING, False), 1.2)
    assert out_hold.state == GuardState.HOLD_DISTANCE
    assert out_hold.cmd.linear_x == pytest.approx(0.0)
    assert out_hold.cmd.angular_z == pytest.approx(0.0)

    # Stay in HOLD_DISTANCE while above release threshold (60)
    out_hyst = fsm.update(RadarReading(PRESENCE_MOVING, 65, DIR_NONE, False), 1.4)
    assert out_hyst.state == GuardState.HOLD_DISTANCE

    # Drop below release threshold -> resume TARGET_LOCK
    out_resume = fsm.update(RadarReading(PRESENCE_MOVING, 55, DIR_NONE, False), 1.6)
    assert out_resume.state == GuardState.TARGET_LOCK

    # Evade on very high approaching energy
    out_evade_energy = fsm.update(
        RadarReading(PRESENCE_MOVING, 90, DIR_APPROACHING, False), 1.8
    )
    assert out_evade_energy.state == GuardState.EVADE
    assert out_evade_energy.cmd.linear_x == pytest.approx(-0.18)

    # Evade on IR obstacle during active tracking
    fsm.update(RadarReading(PRESENCE_MOVING, 40, DIR_NONE, False), 2.0)
    out_evade_ir = fsm.update(RadarReading(PRESENCE_MOVING, 40, DIR_NONE, True), 2.2)
    assert out_evade_ir.state == GuardState.EVADE
    assert out_evade_ir.cmd.linear_x == pytest.approx(-0.18)
    assert out_evade_ir.reason == "evade_ir_obstacle"


def test_static_alert_transition_timeout_and_reset():
    cfg = FsmConfig(static_timeout_sec=10.0, sensor_watchdog_timeout_sec=2.0)
    fsm = SmartGuardFSM(cfg)

    # Transition 2 -> 1 starts static monitoring
    assert fsm.update(RadarReading(PRESENCE_MOVING, 45, DIR_APPROACHING, False), 0.0).state == GuardState.TARGET_LOCK
    out_s0 = fsm.update(RadarReading(PRESENCE_STATIC, 3, DIR_NONE, False), 1.0)
    assert out_s0.state == GuardState.HOLD_DISTANCE
    assert not out_s0.alert_active
    assert out_s0.cmd.linear_x == pytest.approx(0.0)

    # Just before timeout (elapsed = 9.9s)
    out_before = fsm.update(RadarReading(PRESENCE_STATIC, 2, DIR_NONE, False), 10.9)
    assert out_before.state == GuardState.HOLD_DISTANCE
    assert not out_before.alert_active
    assert out_before.static_elapsed_sec == pytest.approx(9.9)

    # At timeout (elapsed = 10.0s) -> STATIC_ALERT
    out_alert = fsm.update(RadarReading(PRESENCE_STATIC, 2, DIR_NONE, False), 11.0)
    assert out_alert.state == GuardState.STATIC_ALERT
    assert out_alert.alert_active
    assert out_alert.cmd.linear_x == pytest.approx(0.0)
    assert out_alert.cmd.angular_z == pytest.approx(0.0)

    # Moving again cancels alert and returns to TARGET_LOCK
    out_move = fsm.update(RadarReading(PRESENCE_MOVING, 40, DIR_NONE, False), 11.5)
    assert out_move.state == GuardState.TARGET_LOCK
    assert not out_move.alert_active

    # Re-entering static must require a full 10s again (timer was reset)
    fsm.update(RadarReading(PRESENCE_STATIC, 2, DIR_NONE, False), 12.0)
    out_early = fsm.update(RadarReading(PRESENCE_STATIC, 2, DIR_NONE, False), 17.0)
    assert out_early.state == GuardState.HOLD_DISTANCE
    assert not out_early.alert_active


def test_static_directly_from_patrol_does_not_trigger_alert():
    fsm = SmartGuardFSM(FsmConfig(static_timeout_sec=5.0))
    fsm.update(RadarReading(PRESENCE_NONE, 0, DIR_NONE, False), 0.0)
    out = fsm.update(RadarReading(PRESENCE_STATIC, 2, DIR_NONE, False), 10.0)
    assert out.state == GuardState.PATROL
    assert not out.alert_active


@pytest.mark.parametrize(
    "setup_reading",
    [
        RadarReading(PRESENCE_MOVING, 40, DIR_APPROACHING, False),
        RadarReading(PRESENCE_MOVING, 80, DIR_APPROACHING, False),
        RadarReading(PRESENCE_MOVING, 92, DIR_APPROACHING, False),
    ],
)
def test_return_to_patrol_on_presence_none(setup_reading):
    # Immediate return (target_lost_timeout_sec = 0.0)
    fsm = SmartGuardFSM(FsmConfig(target_lost_timeout_sec=0.0))
    fsm.update(setup_reading, 1.0)
    out = fsm.update(RadarReading(PRESENCE_NONE, 0, DIR_NONE, False), 2.0)
    assert out.state == GuardState.PATROL
    assert out.cmd.linear_x == pytest.approx(fsm.config.patrol_linear_speed)

    # Delayed return (target_lost_timeout_sec = 1.5s)
    fsm_delayed = SmartGuardFSM(FsmConfig(target_lost_timeout_sec=1.5))
    fsm_delayed.update(setup_reading, 1.0)
    out_wait = fsm_delayed.update(RadarReading(PRESENCE_NONE, 0, DIR_NONE, False), 2.0)
    assert out_wait.state != GuardState.PATROL
    assert out_wait.cmd.linear_x == pytest.approx(0.0)
    out_done = fsm_delayed.update(RadarReading(PRESENCE_NONE, 0, DIR_NONE, False), 3.6)
    assert out_done.state == GuardState.PATROL


def test_return_to_patrol_from_static_alert():
    fsm = SmartGuardFSM(FsmConfig(static_timeout_sec=2.0))
    fsm.update(RadarReading(PRESENCE_MOVING, 50, DIR_APPROACHING, False), 0.0)
    fsm.update(RadarReading(PRESENCE_STATIC, 2, DIR_NONE, False), 0.5)
    assert fsm.update(RadarReading(PRESENCE_STATIC, 2, DIR_NONE, False), 2.6).state == GuardState.STATIC_ALERT

    out_patrol = fsm.update(RadarReading(PRESENCE_NONE, 0, DIR_NONE, False), 3.0)
    assert out_patrol.state == GuardState.PATROL
    assert not out_patrol.alert_active


def test_sensor_watchdog_timeout_and_recovery():
    fsm = SmartGuardFSM(FsmConfig(sensor_watchdog_timeout_sec=1.0))

    # Before any message arrives
    init_out = fsm.tick(0.5)
    assert init_out.watchdog_active
    assert init_out.cmd.linear_x == pytest.approx(0.0)
    assert init_out.cmd.angular_z == pytest.approx(0.0)

    # Fresh update clears watchdog
    active_out = fsm.update(RadarReading(PRESENCE_MOVING, 40, DIR_APPROACHING, False), 1.0)
    assert not active_out.watchdog_active
    assert active_out.cmd.linear_x > 0.0

    # Within timeout window -> still active
    tick_ok = fsm.tick(1.8)
    assert not tick_ok.watchdog_active
    assert tick_ok.cmd.linear_x > 0.0

    # Past timeout -> stops robot
    tick_expired = fsm.tick(2.1)
    assert tick_expired.watchdog_active
    assert tick_expired.cmd.linear_x == pytest.approx(0.0)
    assert tick_expired.cmd.angular_z == pytest.approx(0.0)

    # New sensor packet restores normal control
    recovered = fsm.update(RadarReading(PRESENCE_NONE, 0, DIR_NONE, False), 2.2)
    assert not recovered.watchdog_active
    assert recovered.state == GuardState.PATROL
    assert recovered.cmd.linear_x == pytest.approx(fsm.config.patrol_linear_speed)


def test_scripted_scenario_end_to_end_transitions():
    fsm = SmartGuardFSM(FsmConfig(static_timeout_sec=10.0, sensor_watchdog_timeout_sec=1.0))
    observed_states = []
    ir_rotate_seen = False

    for step in range(350):  # 0.0s .. 34.9s at 10 Hz
        t = step * 0.1
        reading, phase, _, _ = evaluate_scripted_scenario(t, loop=False)
        out = fsm.update(reading, t)
        if not observed_states or observed_states[-1] != out.state:
            observed_states.append(out.state)
        if phase == "ir_obstacle":
            assert out.state == GuardState.PATROL
            assert out.cmd.angular_z > 0.0
            ir_rotate_seen = True

    assert ir_rotate_seen
    assert observed_states == [
        GuardState.PATROL,
        GuardState.TARGET_LOCK,
        GuardState.HOLD_DISTANCE,
        GuardState.EVADE,
        GuardState.HOLD_DISTANCE,
        GuardState.STATIC_ALERT,
        GuardState.PATROL,
    ]
