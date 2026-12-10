#include <Arduino.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>

#include <guard_interfaces/msg/human_radar_state.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <std_srvs/srv/trigger.h>

#include <cstdio>
#include <cstring>

#include "config.h"
#include "r24bbd1_parser.h"

namespace {

enum class AgentState : uint8_t {
  WAITING_AGENT = 0,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED,
};

HardwareSerial RadarSerial(1);
r24bbd1::R24bbd1Parser g_parser;

bool g_has_valid_frame = false;
uint32_t g_last_valid_frame_ms = 0;

AgentState g_agent_state = AgentState::WAITING_AGENT;
uint32_t g_last_ping_ms = 0;
uint32_t g_last_log_ms = 0;

// micro-ROS entities
rcl_allocator_t g_allocator;
rclc_support_t g_support;
rcl_node_t g_node;
rcl_publisher_t g_radar_pub;
rcl_service_t g_get_status_srv;
rcl_service_t g_reset_stats_srv;
rcl_timer_t g_publish_timer;
rclc_executor_t g_executor;

// Static message / service storage (zero heap allocation)
guard_interfaces__msg__HumanRadarState g_radar_msg{};
std_srvs__srv__Trigger_Request g_get_status_req{};
std_srvs__srv__Trigger_Response g_get_status_res{};
std_srvs__srv__Trigger_Request g_reset_stats_req{};
std_srvs__srv__Trigger_Response g_reset_stats_res{};

char g_get_status_msg_buf[64] = {};
char g_reset_stats_msg_buf[64] = {};

// Mutable copies for set_microros_wifi_transports()
char g_wifi_ssid[64] = {};
char g_wifi_pass[64] = {};

bool isSensorOnline(uint32_t now_ms) {
  return g_has_valid_frame &&
         (now_ms - g_last_valid_frame_ms) <= r24bbd1::SENSOR_ONLINE_TIMEOUT_MS;
}

void pollRadarUart() {
  while (RadarSerial.available() > 0) {
    const int raw_byte = RadarSerial.read();
    if (raw_byte < 0) {
      break;
    }

    const auto res = g_parser.feedByte(static_cast<uint8_t>(raw_byte));
    if (res == r24bbd1::ParseResult::FRAME_VALID) {
      g_has_valid_frame = true;
      g_last_valid_frame_ms = millis();
    }
  }
}

void publishTimerCallback(rcl_timer_t* timer, int64_t /*last_call_time*/) {
  if (timer == nullptr) {
    return;
  }

  const uint32_t now_ms = millis();
  const auto& st = g_parser.state();

  g_radar_msg.presence_state = static_cast<uint8_t>(st.presence);
  g_radar_msg.proximity_trend = static_cast<int8_t>(st.proximity);
  g_radar_msg.heart_rate_bpm = st.heart_rate_bpm;
  g_radar_msg.breathing_rate_rpm = st.breathing_rate_rpm;
  g_radar_msg.breathing_status = static_cast<uint8_t>(st.breathing_status);
  g_radar_msg.body_sign = st.body_sign;
  g_radar_msg.in_out_bed = static_cast<uint8_t>(st.in_out_bed);
  g_radar_msg.sleep_state = static_cast<uint8_t>(st.sleep_state);
  g_radar_msg.sensor_online = isSensorOnline(now_ms);
  g_radar_msg.valid_frames = g_parser.validFrames();
  g_radar_msg.crc_errors = g_parser.crcErrors();
  g_radar_msg.uptime_ms = now_ms;

  (void)rcl_publish(&g_radar_pub, &g_radar_msg, nullptr);
}

void getStatusCallback(const void* /*req_msg*/, void* res_msg) {
  auto* res = static_cast<std_srvs__srv__Trigger_Response*>(res_msg);
  const uint32_t now_ms = millis();
  const auto& st = g_parser.state();

  std::snprintf(res->message.data, res->message.capacity,
                "online=%u pres=%u hr=%u br=%u ok=%lu err=%lu",
                isSensorOnline(now_ms) ? 1u : 0u,
                static_cast<unsigned>(st.presence),
                static_cast<unsigned>(st.heart_rate_bpm),
                static_cast<unsigned>(st.breathing_rate_rpm),
                static_cast<unsigned long>(g_parser.validFrames()),
                static_cast<unsigned long>(g_parser.crcErrors()));
  res->message.size = std::strlen(res->message.data);
  res->success = true;
}

void resetStatsCallback(const void* /*req_msg*/, void* res_msg) {
  auto* res = static_cast<std_srvs__srv__Trigger_Response*>(res_msg);

  g_parser.reset();
  g_has_valid_frame = false;
  g_last_valid_frame_ms = 0;

  std::snprintf(res->message.data, res->message.capacity,
                "parser state and stats reset");
  res->message.size = std::strlen(res->message.data);
  res->success = true;
}

void zeroInitEntities() {
  g_support = {};
  g_support.context = rcl_get_zero_initialized_context();
  g_node = rcl_get_zero_initialized_node();
  g_radar_pub = rcl_get_zero_initialized_publisher();
  g_get_status_srv = rcl_get_zero_initialized_service();
  g_reset_stats_srv = rcl_get_zero_initialized_service();
  g_publish_timer = rcl_get_zero_initialized_timer();
  g_executor = rclc_executor_get_zero_initialized_executor();
}

void destroyEntities() {
  rmw_context_t* rmw_context = rcl_context_get_rmw_context(&g_support.context);
  if (rmw_context != nullptr) {
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  }

  (void)rcl_publisher_fini(&g_radar_pub, &g_node);
  (void)rcl_service_fini(&g_get_status_srv, &g_node);
  (void)rcl_service_fini(&g_reset_stats_srv, &g_node);
  (void)rcl_timer_fini(&g_publish_timer);
  (void)rclc_executor_fini(&g_executor);
  (void)rcl_node_fini(&g_node);
  (void)rclc_support_fini(&g_support);

  zeroInitEntities();
}

bool createEntities() {
  zeroInitEntities();
  g_allocator = rcl_get_default_allocator();

  if (rclc_support_init(&g_support, 0, nullptr, &g_allocator) != RCL_RET_OK) {
    return false;
  }

  if (rclc_node_init_default(&g_node, r24bbd1::NODE_NAME, "", &g_support) !=
      RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_publisher_init_default(
          &g_radar_pub, &g_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(guard_interfaces, msg, HumanRadarState),
          r24bbd1::TOPIC_RADAR_STATE) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_service_init_default(
          &g_get_status_srv, &g_node,
          ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger),
          r24bbd1::SRV_GET_STATUS) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_service_init_default(
          &g_reset_stats_srv, &g_node,
          ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger),
          r24bbd1::SRV_RESET_STATS) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_timer_init_default(&g_publish_timer, &g_support,
                              RCL_MS_TO_NS(r24bbd1::PUBLISH_PERIOD_MS),
                              publishTimerCallback) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  // Prepare static string buffers for Trigger responses (zero heap allocation)
  g_get_status_req = {};
  g_get_status_res = {};
  g_get_status_res.message.data = g_get_status_msg_buf;
  g_get_status_res.message.capacity = sizeof(g_get_status_msg_buf);
  g_get_status_res.message.size = 0;

  g_reset_stats_req = {};
  g_reset_stats_res = {};
  g_reset_stats_res.message.data = g_reset_stats_msg_buf;
  g_reset_stats_res.message.capacity = sizeof(g_reset_stats_msg_buf);
  g_reset_stats_res.message.size = 0;

  // Exact handle count: 0 subscriptions + 2 services + 1 timer = 3
  if (rclc_executor_init(&g_executor, &g_support.context,
                         r24bbd1::EXECUTOR_HANDLES,
                         &g_allocator) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_executor_add_service(&g_executor, &g_get_status_srv,
                                &g_get_status_req, &g_get_status_res,
                                getStatusCallback) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_executor_add_service(&g_executor, &g_reset_stats_srv,
                                &g_reset_stats_req, &g_reset_stats_res,
                                resetStatsCallback) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  if (rclc_executor_add_timer(&g_executor, &g_publish_timer) != RCL_RET_OK) {
    destroyEntities();
    return false;
  }

  return true;
}

void logPeriodicStatus(uint32_t now_ms) {
  if ((now_ms - g_last_log_ms) < r24bbd1::SERIAL_LOG_PERIOD_MS) {
    return;
  }
  g_last_log_ms = now_ms;

  const auto& st = g_parser.state();
  Serial.printf(
      "[sensor] agent=%u online=%u pres=%s trend=%s hr=%u br=%u(%s) "
      "sign=%.2f bed=%s sleep=%s ok=%lu err=%lu\n",
      static_cast<unsigned>(g_agent_state),
      isSensorOnline(now_ms) ? 1u : 0u,
      r24bbd1::R24bbd1Parser::presenceStr(st.presence),
      r24bbd1::R24bbd1Parser::proximityStr(st.proximity),
      static_cast<unsigned>(st.heart_rate_bpm),
      static_cast<unsigned>(st.breathing_rate_rpm),
      r24bbd1::R24bbd1Parser::breathingStatusStr(st.breathing_status),
      static_cast<double>(st.body_sign),
      r24bbd1::R24bbd1Parser::bedStateStr(st.in_out_bed),
      r24bbd1::R24bbd1Parser::sleepStateStr(st.sleep_state),
      static_cast<unsigned long>(g_parser.validFrames()),
      static_cast<unsigned long>(g_parser.crcErrors()));
}

}  // namespace

void setup() {
  Serial.begin(r24bbd1::USB_MONITOR_BAUD);
  const uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 2000) {
    delay(10);
  }

  pinMode(r24bbd1::SENSOR_S1_PIN, INPUT);
  pinMode(r24bbd1::SENSOR_S2_PIN, INPUT);

  RadarSerial.begin(r24bbd1::SENSOR_BAUD_RATE, SERIAL_8N1,
                    r24bbd1::SENSOR_RX_PIN, r24bbd1::SENSOR_TX_PIN);
  g_parser.reset();

  std::strncpy(g_wifi_ssid, r24bbd1::WIFI_SSID, sizeof(g_wifi_ssid) - 1);
  std::strncpy(g_wifi_pass, r24bbd1::WIFI_PASS, sizeof(g_wifi_pass) - 1);

  IPAddress agent_ip;
  agent_ip.fromString(r24bbd1::AGENT_IP);

  Serial.printf("[sensor] micro-ROS Wi-Fi UDP -> SSID=%s agent=%s:%u\n",
                g_wifi_ssid, r24bbd1::AGENT_IP, r24bbd1::AGENT_PORT);

  set_microros_wifi_transports(g_wifi_ssid, g_wifi_pass, agent_ip,
                               r24bbd1::AGENT_PORT);

  g_agent_state = AgentState::WAITING_AGENT;
  g_last_ping_ms = millis();
  g_last_log_ms = millis();
}

void loop() {
  // Always drain radar UART regardless of micro-ROS agent state
  pollRadarUart();

  const uint32_t now_ms = millis();

  switch (g_agent_state) {
    case AgentState::WAITING_AGENT:
      if ((now_ms - g_last_ping_ms) >= r24bbd1::AGENT_PING_INTERVAL_MS) {
        g_last_ping_ms = now_ms;
        if (rmw_uros_ping_agent(r24bbd1::AGENT_PING_TIMEOUT_MS,
                                r24bbd1::AGENT_PING_ATTEMPTS) == RMW_RET_OK) {
          g_agent_state = AgentState::AGENT_AVAILABLE;
        }
      }
      break;

    case AgentState::AGENT_AVAILABLE:
      if (createEntities()) {
        Serial.println("[sensor] micro-ROS agent connected");
        g_agent_state = AgentState::AGENT_CONNECTED;
        g_last_ping_ms = now_ms;
      } else {
        Serial.println("[sensor] failed to create micro-ROS entities, retrying");
        destroyEntities();
        g_agent_state = AgentState::WAITING_AGENT;
      }
      break;

    case AgentState::AGENT_CONNECTED:
      if ((now_ms - g_last_ping_ms) >= r24bbd1::AGENT_PING_INTERVAL_MS) {
        g_last_ping_ms = now_ms;
        if (rmw_uros_ping_agent(r24bbd1::AGENT_PING_TIMEOUT_MS,
                                r24bbd1::AGENT_PING_ATTEMPTS) != RMW_RET_OK) {
          g_agent_state = AgentState::AGENT_DISCONNECTED;
          break;
        }
      }
      (void)rclc_executor_spin_some(
          &g_executor, RCL_MS_TO_NS(r24bbd1::EXECUTOR_SPIN_TIMEOUT_MS));
      break;

    case AgentState::AGENT_DISCONNECTED:
      Serial.println("[sensor] micro-ROS agent disconnected, cleaning up");
      destroyEntities();
      g_agent_state = AgentState::WAITING_AGENT;
      g_last_ping_ms = now_ms;
      break;
  }

  logPeriodicStatus(now_ms);
}
