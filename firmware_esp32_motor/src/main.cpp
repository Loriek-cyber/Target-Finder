#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist.h>
#include <guard_interfaces/msg/motor_status.h>
#include <std_msgs/msg/string.h>
#include <std_srvs/srv/set_bool.h>
#include <std_srvs/srv/trigger.h>

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "config.h"
#include "motor_controller.h"
#include "ui_peripherals.h"

namespace {

using namespace smart_guard;

// 2 subscriptions (/cmd_vel, /guard/fsm_state)
// + 2 services (/motor/emergency_stop, /motor/set_enabled)
// + 1 timer (10 Hz /motor/status) = 5 executor handles
constexpr size_t EXECUTOR_HANDLES = 5;

enum class AgentState : uint8_t {
  WAITING_AGENT = 0,
  AGENT_AVAILABLE = 1,
  AGENT_CONNECTED = 2,
  AGENT_DISCONNECTED = 3,
};

MotorController g_motors;
UiPeripherals g_ui;

AgentState g_agent_state = AgentState::WAITING_AGENT;
uint32_t g_last_ping_ms = 0;
uint32_t g_cmd_vel_count = 0;

// micro-ROS core entities
rcl_allocator_t g_allocator;
rclc_support_t g_support;
rcl_node_t g_node;
rcl_publisher_t g_status_pub;
rcl_subscription_t g_cmd_vel_sub;
rcl_subscription_t g_fsm_state_sub;
rcl_service_t g_estop_srv;
rcl_service_t g_set_enabled_srv;
rcl_timer_t g_status_timer;
rclc_executor_t g_executor;

// Static message & service storage (zero dynamic heap allocation)
guard_interfaces__msg__MotorStatus g_status_msg;
geometry_msgs__msg__Twist g_cmd_vel_msg;
std_msgs__msg__String g_fsm_state_msg;
std_srvs__srv__Trigger_Request g_estop_req;
std_srvs__srv__Trigger_Response g_estop_res;
std_srvs__srv__SetBool_Request g_set_enabled_req;
std_srvs__srv__SetBool_Response g_set_enabled_res;

char g_fsm_state_rx_buf[64] = {};
char g_fsm_state_label[32] = "WAITING_AGENT";
char g_estop_res_buf[64] = {};
char g_set_enabled_res_buf[64] = {};
char g_ip_str[20] = "0.0.0.0";

// Mutable Wi-Fi buffers required by set_microros_wifi_transports
char g_wifi_ssid_buf[64] = {};
char g_wifi_pass_buf[64] = {};

void setFsmLabel(const char* label) {
  if (label == nullptr || label[0] == '\0') {
    std::snprintf(g_fsm_state_label, sizeof(g_fsm_state_label), "---");
    return;
  }
  std::snprintf(g_fsm_state_label, sizeof(g_fsm_state_label), "%s", label);
}

void initStaticMessageBuffers() {
  std::memset(&g_status_msg, 0, sizeof(g_status_msg));
  std::memset(&g_cmd_vel_msg, 0, sizeof(g_cmd_vel_msg));
  std::memset(&g_estop_req, 0, sizeof(g_estop_req));
  std::memset(&g_set_enabled_req, 0, sizeof(g_set_enabled_req));

  g_fsm_state_rx_buf[0] = '\0';
  g_fsm_state_msg.data.data = g_fsm_state_rx_buf;
  g_fsm_state_msg.data.size = 0;
  g_fsm_state_msg.data.capacity = sizeof(g_fsm_state_rx_buf);

  g_estop_res_buf[0] = '\0';
  g_estop_res.success = false;
  g_estop_res.message.data = g_estop_res_buf;
  g_estop_res.message.size = 0;
  g_estop_res.message.capacity = sizeof(g_estop_res_buf);

  g_set_enabled_res_buf[0] = '\0';
  g_set_enabled_res.success = false;
  g_set_enabled_res.message.data = g_set_enabled_res_buf;
  g_set_enabled_res.message.size = 0;
  g_set_enabled_res.message.capacity = sizeof(g_set_enabled_res_buf);
}

void zeroInitEntities() {
  g_node = rcl_get_zero_initialized_node();
  g_status_pub = rcl_get_zero_initialized_publisher();
  g_cmd_vel_sub = rcl_get_zero_initialized_subscription();
  g_fsm_state_sub = rcl_get_zero_initialized_subscription();
  g_estop_srv = rcl_get_zero_initialized_service();
  g_set_enabled_srv = rcl_get_zero_initialized_service();
  g_status_timer = rcl_get_zero_initialized_timer();
  g_executor = rclc_executor_get_zero_initialized_executor();
  std::memset(&g_support, 0, sizeof(g_support));
}

void cmdVelCallback(const void* msgin) {
  const auto* msg = static_cast<const geometry_msgs__msg__Twist*>(msgin);
  if (msg == nullptr) {
    return;
  }

  ++g_cmd_vel_count;

  if (g_ui.mode() == RobotMode::STANDBY_SAFE) {
    g_motors.emergencyStop();
    return;
  }

  g_motors.setTwist(static_cast<float>(msg->linear.x),
                    static_cast<float>(msg->linear.y),
                    static_cast<float>(msg->angular.z), millis());
}

void fsmStateCallback(const void* msgin) {
  const auto* msg = static_cast<const std_msgs__msg__String*>(msgin);
  if (msg == nullptr || msg->data.data == nullptr) {
    return;
  }

  const size_t copy_len =
      std::min<size_t>(msg->data.size, sizeof(g_fsm_state_label) - 1);
  std::memcpy(g_fsm_state_label, msg->data.data, copy_len);
  g_fsm_state_label[copy_len] = '\0';
}

void estopServiceCallback(const void* req_msg, void* res_msg) {
  (void)req_msg;
  auto* res = static_cast<std_srvs__srv__Trigger_Response*>(res_msg);
  if (res == nullptr) {
    return;
  }

  g_motors.latchEmergencyStop();
  res->success = true;
  const int written =
      std::snprintf(g_estop_res_buf, sizeof(g_estop_res_buf),
                    "Emergency stop latched; motors disabled");
  res->message.data = g_estop_res_buf;
  res->message.capacity = sizeof(g_estop_res_buf);
  res->message.size =
      (written > 0)
          ? std::min<size_t>(static_cast<size_t>(written),
                             sizeof(g_estop_res_buf) - 1)
          : 0;
}

void setEnabledServiceCallback(const void* req_msg, void* res_msg) {
  const auto* req = static_cast<const std_srvs__srv__SetBool_Request*>(req_msg);
  auto* res = static_cast<std_srvs__srv__SetBool_Response*>(res_msg);
  if (req == nullptr || res == nullptr) {
    return;
  }

  g_motors.setEnabled(req->data);
  res->success = true;
  const int written = std::snprintf(
      g_set_enabled_res_buf, sizeof(g_set_enabled_res_buf), "%s",
      req->data ? "Motors enabled (estop cleared)"
                : "Motors disabled and stopped");
  res->message.data = g_set_enabled_res_buf;
  res->message.capacity = sizeof(g_set_enabled_res_buf);
  res->message.size =
      (written > 0)
          ? std::min<size_t>(static_cast<size_t>(written),
                             sizeof(g_set_enabled_res_buf) - 1)
          : 0;
}

void statusTimerCallback(rcl_timer_t* timer, int64_t last_call_time) {
  (void)last_call_time;
  if (timer == nullptr) {
    return;
  }

  const WheelCommands& wheels = g_motors.wheels();

  g_status_msg.motors_enabled = g_motors.motorsEnabled();
  g_status_msg.estop_active = g_motors.estopActive();
  g_status_msg.watchdog_tripped = g_motors.isWatchdogTripped();
  g_status_msg.ir_obstacle = g_ui.readIrObstacle();
  g_status_msg.robot_mode =
      (g_ui.mode() == RobotMode::AUTO_GUARD)
          ? guard_interfaces__msg__MotorStatus__MODE_AUTO
          : guard_interfaces__msg__MotorStatus__MODE_STANDBY;
  g_status_msg.cmd_linear_x = g_motors.lastLinearX();
  g_status_msg.cmd_linear_y = g_motors.lastLinearY();
  g_status_msg.cmd_angular_z = g_motors.lastAngularZ();
  g_status_msg.wheel_fl = wheels.fl;
  g_status_msg.wheel_fr = wheels.fr;
  g_status_msg.wheel_rl = wheels.rl;
  g_status_msg.wheel_rr = wheels.rr;
  g_status_msg.temperature_c = g_ui.temperatureC();
  g_status_msg.humidity_pct = g_ui.humidityPct();
  g_status_msg.dht_valid = g_ui.hasDhtReading();
  g_status_msg.cmd_vel_count = g_cmd_vel_count;
  g_status_msg.uptime_ms = millis();

  (void)rcl_publish(&g_status_pub, &g_status_msg, nullptr);
}

void destroyEntities() {
  if (g_support.context.impl != nullptr) {
    rmw_context_t* rmw_context = rcl_context_get_rmw_context(&g_support.context);
    if (rmw_context != nullptr) {
      (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
    }
  }

  (void)rclc_executor_fini(&g_executor);
  (void)rcl_timer_fini(&g_status_timer);
  (void)rcl_service_fini(&g_set_enabled_srv, &g_node);
  (void)rcl_service_fini(&g_estop_srv, &g_node);
  (void)rcl_subscription_fini(&g_fsm_state_sub, &g_node);
  (void)rcl_subscription_fini(&g_cmd_vel_sub, &g_node);
  (void)rcl_publisher_fini(&g_status_pub, &g_node);
  (void)rcl_node_fini(&g_node);
  (void)rclc_support_fini(&g_support);

  zeroInitEntities();
}

bool createEntities() {
  zeroInitEntities();
  initStaticMessageBuffers();

  g_allocator = rcl_get_default_allocator();

  if (rclc_support_init(&g_support, 0, nullptr, &g_allocator) != RCL_RET_OK) {
    return false;
  }

  if (rclc_node_init_default(&g_node, NODE_NAME, "", &g_support) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_publisher_init_default(
          &g_status_pub, &g_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(guard_interfaces, msg, MotorStatus),
          TOPIC_MOTOR_STATUS) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_subscription_init_default(
          &g_cmd_vel_sub, &g_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
          TOPIC_CMD_VEL) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_subscription_init_default(
          &g_fsm_state_sub, &g_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
          TOPIC_FSM_STATE) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_service_init_default(
          &g_estop_srv, &g_node,
          ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger),
          SRV_EMERGENCY_STOP) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_service_init_default(
          &g_set_enabled_srv, &g_node,
          ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, SetBool),
          SRV_SET_ENABLED) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_timer_init_default(&g_status_timer, &g_support,
                              RCL_MS_TO_NS(STATUS_PUBLISH_PERIOD_MS),
                              statusTimerCallback) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_executor_init(&g_executor, &g_support.context, EXECUTOR_HANDLES,
                         &g_allocator) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_executor_add_subscription(&g_executor, &g_cmd_vel_sub, &g_cmd_vel_msg,
                                     &cmdVelCallback,
                                     ON_NEW_DATA) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_executor_add_subscription(&g_executor, &g_fsm_state_sub,
                                     &g_fsm_state_msg, &fsmStateCallback,
                                     ON_NEW_DATA) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_executor_add_service(&g_executor, &g_estop_srv, &g_estop_req,
                                &g_estop_res,
                                &estopServiceCallback) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_executor_add_service(&g_executor, &g_set_enabled_srv,
                                &g_set_enabled_req, &g_set_enabled_res,
                                &setEnabledServiceCallback) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_executor_add_timer(&g_executor, &g_status_timer) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  return true;
}

void refreshLocalIpString() {
  if (WiFi.status() == WL_CONNECTED) {
    const IPAddress ip = WiFi.localIP();
    std::snprintf(g_ip_str, sizeof(g_ip_str), "%u.%u.%u.%u", ip[0], ip[1],
                  ip[2], ip[3]);
  } else {
    std::snprintf(g_ip_str, sizeof(g_ip_str), "NO_WIFI");
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);

  g_motors.begin();
  g_ui.begin();
  zeroInitEntities();
  initStaticMessageBuffers();

  std::snprintf(g_wifi_ssid_buf, sizeof(g_wifi_ssid_buf), "%s", WIFI_SSID);
  std::snprintf(g_wifi_pass_buf, sizeof(g_wifi_pass_buf), "%s", WIFI_PASS);

  IPAddress agent_ip(AGENT_IP_0, AGENT_IP_1, AGENT_IP_2, AGENT_IP_3);
  Serial.printf("[esp32_motor_node] Wi-Fi '%s' -> micro-ROS Agent %u.%u.%u.%u:%u\n",
                WIFI_SSID, AGENT_IP_0, AGENT_IP_1, AGENT_IP_2, AGENT_IP_3,
                AGENT_PORT);

  set_microros_wifi_transports(g_wifi_ssid_buf, g_wifi_pass_buf, agent_ip,
                               AGENT_PORT);
  refreshLocalIpString();
  Serial.printf("[esp32_motor_node] Local IP: %s\n", g_ip_str);

  g_agent_state = AgentState::WAITING_AGENT;
  g_last_ping_ms = millis();
  setFsmLabel("WAIT_AGENT");
}

void loop() {
  const uint32_t now_ms = millis();

  if (g_ui.pollModeButton(now_ms) && g_ui.mode() == RobotMode::STANDBY_SAFE) {
    g_motors.emergencyStop();
  }

  switch (g_agent_state) {
    case AgentState::WAITING_AGENT:
      g_motors.emergencyStop();
      if (static_cast<uint32_t>(now_ms - g_last_ping_ms) >= AGENT_PING_WAIT_MS) {
        g_last_ping_ms = now_ms;
        refreshLocalIpString();
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
          g_agent_state = AgentState::AGENT_AVAILABLE;
        }
      }
      break;

    case AgentState::AGENT_AVAILABLE:
      if (createEntities()) {
        g_agent_state = AgentState::AGENT_CONNECTED;
        g_last_ping_ms = now_ms;
        setFsmLabel("CONNECTED");
        Serial.println("[esp32_motor_node] micro-ROS agent connected");
      } else {
        g_motors.emergencyStop();
        destroyEntities();
        g_agent_state = AgentState::WAITING_AGENT;
      }
      break;

    case AgentState::AGENT_CONNECTED:
      if (static_cast<uint32_t>(now_ms - g_last_ping_ms) >=
          AGENT_PING_CONNECTED_MS) {
        g_last_ping_ms = now_ms;
        if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
          g_agent_state = AgentState::AGENT_DISCONNECTED;
          break;
        }
      }
      (void)rclc_executor_spin_some(&g_executor, RCL_MS_TO_NS(10));
      g_motors.updateWatchdog(now_ms);
      break;

    case AgentState::AGENT_DISCONNECTED:
      g_motors.emergencyStop();
      destroyEntities();
      setFsmLabel("DISCONNECTED");
      Serial.println("[esp32_motor_node] micro-ROS agent disconnected -> ESTOP");
      g_agent_state = AgentState::WAITING_AGENT;
      g_last_ping_ms = now_ms;
      break;
  }

  UiStatusSnapshot snapshot;
  snapshot.fsm_state = g_fsm_state_label;
  snapshot.ip_address = g_ip_str;
  snapshot.agent_connected = (g_agent_state == AgentState::AGENT_CONNECTED);
  snapshot.motors_enabled = g_motors.motorsEnabled();
  snapshot.estop_active = g_motors.estopActive();
  snapshot.watchdog_tripped = g_motors.isWatchdogTripped();
  snapshot.ir_obstacle = g_ui.readIrObstacle();
  g_ui.update(now_ms, snapshot);
}
