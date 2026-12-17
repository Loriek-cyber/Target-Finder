#!/usr/bin/env python3
"""Live Smart Guard ROS 2 + micro-ROS diagnostic dashboard."""

import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from guard_interfaces.msg import HumanRadarState, MotorStatus

PRESENCE_MAP = {0: "NONE", 1: "STATIC", 2: "MOVING", 255: "UNKNOWN"}
PROXIMITY_MAP = {-1: "MOVING_AWAY", 0: "NONE", 1: "APPROACHING"}
BREATH_MAP = {0: "NONE", 1: "NORMAL", 2: "RAPID", 3: "SLOW", 255: "UNKNOWN"}
MODE_MAP = {0: "STANDBY", 1: "AUTO_GUARD"}


class DashboardNode(Node):
    def __init__(self):
        super().__init__("smart_guard_dashboard")
        self.lock = threading.Lock()
        self.radar = None
        self.radar_ts = 0.0
        self.radar_count = 0

        self.motor = None
        self.motor_ts = 0.0
        self.motor_count = 0

        self.fsm_state = "—"
        self.fsm_ts = 0.0

        self.cmd_vel = None
        self.cmd_vel_ts = 0.0

        self.create_subscription(HumanRadarState, "/mmwave/state", self._on_radar, 10)
        self.create_subscription(MotorStatus, "/motor/status", self._on_motor, 10)
        self.create_subscription(String, "/guard/fsm_state", self._on_fsm, 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)

    def _on_radar(self, msg):
        with self.lock:
            self.radar = msg
            self.radar_ts = time.monotonic()
            self.radar_count += 1

    def _on_motor(self, msg):
        with self.lock:
            self.motor = msg
            self.motor_ts = time.monotonic()
            self.motor_count += 1

    def _on_fsm(self, msg):
        with self.lock:
            self.fsm_state = msg.data
            self.fsm_ts = time.monotonic()

    def _on_cmd(self, msg):
        with self.lock:
            self.cmd_vel = msg
            self.cmd_vel_ts = time.monotonic()


def check_agent_status():
    try:
        out = subprocess.check_output(
            ["docker", "inspect", "-f", "{{.State.Running}}", "micro_ros_agent"],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=1.5,
        ).strip()
        if out == "true":
            logs = subprocess.check_output(
                ["docker", "logs", "--tail", "30", "micro_ros_agent"],
                stderr=subprocess.STDOUT,
                text=True,
                timeout=1.5,
            )
            sessions = logs.count("session established")
            return True, f"ATTIVO (UDP :8888) | sessioni loggate: {sessions}"
        return False, "NON IN ESECUZIONE"
    except Exception:
        return False, "CONTAINER ASSENTE"


class DashboardApp:
    def __init__(self, ros_node: DashboardNode):
        self.node = ros_node
        self.root = tk.Tk()
        self.root.title("Smart Guard — Stato ROS 2 & ESP32 (Live)")
        self.root.configure(bg="#12161f")
        self.root.geometry("760x560")

        self.agent_ok = False
        self.agent_text = "Verifica..."
        self._last_agent_check = 0.0

        self._build_ui()
        self._refresh()

    def _card(self, parent, title):
        frame = tk.Frame(parent, bg="#1c2331", bd=1, relief="solid", padx=12, pady=10)
        frame.pack(fill="x", padx=14, pady=6)
        header = tk.Frame(frame, bg="#1c2331")
        header.pack(fill="x")
        lbl = tk.Label(
            header, text=title, font=("Sans", 11, "bold"), fg="#e6edf3", bg="#1c2331"
        )
        lbl.pack(side="left")
        badge = tk.Label(
            header,
            text="OFFLINE",
            font=("Sans", 9, "bold"),
            fg="#ffffff",
            bg="#b91c1c",
            padx=8,
            pady=2,
        )
        badge.pack(side="right")
        body = tk.Label(
            frame,
            text="In attesa di dati...",
            font=("Monospace", 10),
            fg="#cbd5e1",
            bg="#1c2331",
            justify="left",
            anchor="w",
        )
        body.pack(fill="x", pady=(6, 0))
        return badge, body

    def _build_ui(self):
        top = tk.Label(
            self.root,
            text="SMART GUARD — LIVE MONITOR (IP PC: 10.108.108.201:8888)",
            font=("Sans", 13, "bold"),
            fg="#60a5fa",
            bg="#12161f",
            pady=10,
        )
        top.pack(fill="x")

        self.agent_badge, self.agent_body = self._card(self.root, "1. micro-ROS Agent (Docker UDP)")
        self.guard_badge, self.guard_body = self._card(self.root, "2. Smart Guard FSM (/guard/fsm_state & /cmd_vel)")
        self.sensor_badge, self.sensor_body = self._card(self.root, "3. ESP32 Sensor — Radar R24BBD1 (/mmwave/state)")
        self.motor_badge, self.motor_body = self._card(self.root, "4. ESP32 Motor — Mecanum + Sensori (/motor/status)")

        footer = tk.Label(
            self.root,
            text="Aggiornamento automatico ogni 250 ms • Verde = dati ricevuti negli ultimi 2 s",
            font=("Sans", 9),
            fg="#94a3b8",
            bg="#12161f",
            pady=8,
        )
        footer.pack(side="bottom")

    @staticmethod
    def _set_badge(badge, ok, text_ok="ONLINE", text_bad="OFFLINE"):
        if ok:
            badge.config(text=text_ok, bg="#15803d")
        else:
            badge.config(text=text_bad, bg="#b91c1c")

    def _refresh(self):
        now = time.monotonic()

        if now - self._last_agent_check > 2.0:
            self._last_agent_check = now
            self.agent_ok, self.agent_text = check_agent_status()

        self._set_badge(self.agent_badge, self.agent_ok, "ATTIVO", "OFFLINE")
        self.agent_body.config(text=f"Stato: {self.agent_text}")

        with self.node.lock:
            radar = self.node.radar
            radar_age = now - self.node.radar_ts if self.node.radar_ts else 999.0
            radar_cnt = self.node.radar_count

            motor = self.node.motor
            motor_age = now - self.node.motor_ts if self.node.motor_ts else 999.0
            motor_cnt = self.node.motor_count

            fsm_state = self.node.fsm_state
            fsm_age = now - self.node.fsm_ts if self.node.fsm_ts else 999.0

            cmd = self.node.cmd_vel
            cmd_age = now - self.node.cmd_vel_ts if self.node.cmd_vel_ts else 999.0

        # Guard FSM
        guard_ok = fsm_age < 2.0 or cmd_age < 2.0
        self._set_badge(self.guard_badge, guard_ok, "ATTIVO", "IN ATTESA")
        if cmd is not None:
            cmd_str = f"vx={cmd.linear.x:+.2f} m/s | vy={cmd.linear.y:+.2f} m/s | wz={cmd.angular.z:+.2f} rad/s"
        else:
            cmd_str = "nessun /cmd_vel"
        self.guard_body.config(
            text=f"FSM: {fsm_state}   |   Comando: {cmd_str}"
        )

        # Sensor ESP32
        sensor_ok = radar is not None and radar_age < 2.0
        self._set_badge(self.sensor_badge, sensor_ok, "CONNESSA", "NON CONNESSA")
        if radar is not None:
            pres = PRESENCE_MAP.get(radar.presence_state, str(radar.presence_state))
            prox = PROXIMITY_MAP.get(radar.proximity_trend, str(radar.proximity_trend))
            br_st = BREATH_MAP.get(radar.breathing_status, str(radar.breathing_status))
            self.sensor_body.config(
                text=(
                    f"Radar online: {radar.sensor_online}  |  Presenza: {pres}  |  Trend: {prox}\n"
                    f"HR: {radar.heart_rate_bpm} BPM  |  Respiro: {radar.breathing_rate_rpm} RPM ({br_st})  |  BodySign: {radar.body_sign:.1f}\n"
                    f"Msg ricevuti: {radar_cnt}  |  Frame validi: {radar.valid_frames}  |  CRC err: {radar.crc_errors}  |  Età: {radar_age:.1f}s"
                )
            )
        else:
            self.sensor_body.config(
                text="Nessun messaggio su /mmwave/state — verifica alimentazione ESP32 Sensor e Wi-Fi 'S23 di Arjel'."
            )

        # Motor ESP32
        motor_ok = motor is not None and motor_age < 2.0
        self._set_badge(self.motor_badge, motor_ok, "CONNESSA", "NON CONNESSA")
        if motor is not None:
            mode = MODE_MAP.get(motor.robot_mode, str(motor.robot_mode))
            dht = (
                f"{motor.temperature_c:.1f}°C / {motor.humidity_pct:.0f}%"
                if motor.dht_valid
                else "N/D"
            )
            self.motor_body.config(
                text=(
                    f"Modalità: {mode}  |  Motori abilitati: {motor.motors_enabled}  |  E-Stop: {motor.estop_active}  |  Watchdog: {motor.watchdog_tripped}\n"
                    f"IR Ostacolo: {motor.ir_obstacle}  |  DHT11: {dht}  |  cmd_vel rx: {motor.cmd_vel_count}\n"
                    f"Ruote: FL={motor.wheel_fl:+.2f} FR={motor.wheel_fr:+.2f} RL={motor.wheel_rl:+.2f} RR={motor.wheel_rr:+.2f}  |  Msg: {motor_cnt} (Età: {motor_age:.1f}s)"
                )
            )
        else:
            self.motor_body.config(
                text="Nessun messaggio su /motor/status — verifica alimentazione ESP32 Motor e Wi-Fi 'S23 di Arjel'."
            )

        self.root.after(250, self._refresh)

    def run(self):
        self.root.mainloop()


def main():
    rclpy.init()
    node = DashboardNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        app = DashboardApp(node)
        app.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
