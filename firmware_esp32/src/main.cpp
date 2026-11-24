#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <geometry_msgs/msg/twist.h>
#include <guard_interfaces/msg/human_radar_state.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/string.h>

#include <cstring>

#include "config.h"
#include "motor_controller.h"
#include "mr24hpc1_parser.h"
#include "ui_peripherals.h"

namespace {

enum class AgentState : uint8_t {
  WAITING_AGENT = 0,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED,
};

smart_guard::Mr24hpc1Parser g_radar_parser;
smart_guard::MotorController g_motors(smart_guard::MOTOR_PINS);
smart_guard::UiPeripherals g_ui;

rcl_allocator_t g_allocator;
rclc_support_t g_support;
rcl_node_t g_node;
rcl_publisher_t g_radar_pub;
rcl_subscription_t g_cmd_vel_sub;
rcl_subscription_t g_fsm_state_sub;
rclc_executor_t g_executor;

guard_interfaces__msg__HumanRadarState g_radar_msg;
geometry_msgs__msg__Twist g_cmd_vel_msg;
std_msgs__msg__String g_fsm_state_msg;
char g_fsm_state_buf[32] = "INIT";

AgentState g_agent_state = AgentState::WAITING_AGENT;
uint32_t g_last_radar_pub_ms = 0;

void cmdVelCallback(const void* msgin) {
  const auto* twist = static_cast<const geometry_msgs__msg__Twist*>(msgin);
  if (g_ui.mode() == smart_guard::RobotMode::STANDBY_SAFE) {
    g_motors.emergencyStop();
    return;
  }
  g_motors.setTwist(static_cast<float>(twist->linear.x),
                    static_cast<float>(twist->angular.z), millis());
}

void fsmStateCallback(const void* msgin) {
  const auto* msg = static_cast<const std_msgs__msg__String*>(msgin);
  const size_t len = msg->data.size < (sizeof(g_fsm_state_buf) - 1)
                         ? msg->data.size
                         : (sizeof(g_fsm_state_buf) - 1);
  if (len > 0 && msg->data.data != nullptr) {
    std::memcpy(g_fsm_state_buf, msg->data.data, len);
  }
  g_fsm_state_buf[len] = '\0';
}

bool createMicroRosEntities() {
  g_allocator = rcl_get_default_allocator();
  if (rclc_support_init(&g_support, 0, nullptr, &g_allocator) != RCL_RET_OK) {
    return false;
  }
  if (rclc_node_init_default(&g_node, smart_guard::ROS_NODE_NAME, "", &g_support) !=
      RCL_RET_OK) {
    return false;
  }

  if (rclc_publisher_init_default(
          &g_radar_pub, &g_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(guard_interfaces, msg, HumanRadarState),
          "/mmwave/state") != RCL_RET_OK) {
    return false;
  }

  if (rclc_subscription_init_default(
          &g_cmd_vel_sub, &g_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
          "/cmd_vel") != RCL_RET_OK) {
    return false;
  }

  g_fsm_state_msg.data.data = g_fsm_state_buf;
  g_fsm_state_msg.data.capacity = sizeof(g_fsm_state_buf);
  g_fsm_state_msg.data.size = 0;

  if (rclc_subscription_init_default(
          &g_fsm_state_sub, &g_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
          "/guard/fsm_state") != RCL_RET_OK) {
    return false;
  }

  if (rclc_executor_init(&g_executor, &g_support.context, 2, &g_allocator) !=
      RCL_RET_OK) {
    return false;
  }
  if (rclc_executor_add_subscription(&g_executor, &g_cmd_vel_sub, &g_cmd_vel_msg,
                                     &cmdVelCallback, ON_NEW_DATA) != RCL_RET_OK) {
    return false;
  }
  if (rclc_executor_add_subscription(&g_executor, &g_fsm_state_sub, &g_fsm_state_msg,
                                     &fsmStateCallback, ON_NEW_DATA) != RCL_RET_OK) {
    return false;
  }
  return true;
}

void destroyMicroRosEntities() {
  g_motors.emergencyStop();
  rmw_context_t* rmw_ctx = rcl_context_get_rmw_context(&g_support.context);
  if (rmw_ctx != nullptr) {
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_ctx, 0);
  }
  (void)rcl_publisher_fini(&g_radar_pub, &g_node);
  (void)rcl_subscription_fini(&g_cmd_vel_sub, &g_node);
  (void)rcl_subscription_fini(&g_fsm_state_sub, &g_node);
  (void)rclc_executor_fini(&g_executor);
  (void)rcl_node_fini(&g_node);
  (void)rclc_support_fini(&g_support);
  std::strncpy(g_fsm_state_buf, "DISCONNECTED", sizeof(g_fsm_state_buf));
}

}  // namespace

void setup() {
  Serial.begin(115200);
  Serial2.begin(smart_guard::RADAR_BAUDRATE, SERIAL_8N1,
                smart_guard::RADAR_RX_PIN, smart_guard::RADAR_TX_PIN);

  g_motors.begin();
  g_ui.begin();
  g_radar_parser.reset();

  char ssid[sizeof(smart_guard::WIFI_SSID)];
  char pass[sizeof(smart_guard::WIFI_PASSWORD)];
  std::memcpy(ssid, smart_guard::WIFI_SSID, sizeof(ssid));
  std::memcpy(pass, smart_guard::WIFI_PASSWORD, sizeof(pass));

  set_microros_wifi_transports(ssid, pass, smart_guard::AGENT_IP,
                               smart_guard::AGENT_PORT);
  g_agent_state = AgentState::WAITING_AGENT;
}

void loop() {
  const uint32_t now_ms = millis();

  // 1. Non-blocking UART read from MR24HPC1
  while (Serial2.available() > 0) {
    const int raw_byte = Serial2.read();
    if (raw_byte >= 0) {
      g_radar_parser.feedByte(static_cast<uint8_t>(raw_byte), now_ms);
    }
  }

  // 2. Local safety inputs (IR obstacle + mode toggle button)
  const bool ir_obstacle = g_ui.readIrObstacle();
  if (g_ui.pollModeButton(now_ms) &&
      g_ui.mode() == smart_guard::RobotMode::STANDBY_SAFE) {
    g_motors.emergencyStop();
  }

  // 3. Hardware motor watchdog (> 500 ms without /cmd_vel -> stop)
  g_motors.updateWatchdog(now_ms);

  // 4. micro-ROS agent connection & execution state machine
  switch (g_agent_state) {
    case AgentState::WAITING_AGENT:
      if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
        g_agent_state = AgentState::AGENT_AVAILABLE;
      }
      break;

    case AgentState::AGENT_AVAILABLE:
      if (createMicroRosEntities()) {
        std::strncpy(g_fsm_state_buf, "CONNECTED", sizeof(g_fsm_state_buf));
        g_agent_state = AgentState::AGENT_CONNECTED;
      } else {
        destroyMicroRosEntities();
        g_agent_state = AgentState::WAITING_AGENT;
      }
      break;

    case AgentState::AGENT_CONNECTED:
      if (rmw_uros_ping_agent(50, 1) != RMW_RET_OK) {
        g_agent_state = AgentState::AGENT_DISCONNECTED;
        break;
      }
      (void)rclc_executor_spin_some(&g_executor, RCL_MS_TO_NS(10));

      if ((now_ms - g_last_radar_pub_ms) >= smart_guard::RADAR_PUBLISH_PERIOD_MS) {
        g_last_radar_pub_ms = now_ms;
        const auto& radar = g_radar_parser.state();
        g_radar_msg.presence_state = radar.presence_state;
        g_radar_msg.movement_energy = radar.movement_energy;
        g_radar_msg.direction = radar.direction;
        g_radar_msg.ir_obstacle = ir_obstacle;
        if (rcl_publish(&g_radar_pub, &g_radar_msg, nullptr) != RCL_RET_OK) {
          g_agent_state = AgentState::AGENT_DISCONNECTED;
        }
      }
      break;

    case AgentState::AGENT_DISCONNECTED:
      destroyMicroRosEntities();
      g_agent_state = AgentState::WAITING_AGENT;
      break;
  }

  // 5. Refresh OLED, LED, and buzzer
  g_ui.update(now_ms, g_fsm_state_buf, g_radar_parser.state(), ir_obstacle,
              g_agent_state == AgentState::AGENT_CONNECTED,
              g_motors.isWatchdogTripped());
}
