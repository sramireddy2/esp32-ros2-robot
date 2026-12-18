/*
 * micro-ROS node "base_controller": the robot's interface to ROS 2.
 *
 *   sub  /cmd_vel        geometry_msgs/Twist          (best effort: latest wins)
 *   sub  /estop          std_msgs/Bool                (reliable)
 *   pub  /odom           nav_msgs/Odometry            CONFIG_ROS_ODOM_RATE_HZ
 *   pub  /tf             tf2_msgs/TFMessage           odom -> base_link
 *   pub  /joint_states   sensor_msgs/JointState       wheel angles / speeds
 *   pub  /diagnostics    diagnostic_msgs/DiagnosticArray  1 Hz
 *
 * Runs on core 0 with an agent-connection state machine:
 *   WAITING_AGENT -> (ping ok) -> CONNECTED -> (ping lost) -> teardown -> WAITING_AGENT
 * Losing the link is safe: the base's command timeout stops the robot.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ROS_LINK_NO_WIFI = 0,
    ROS_LINK_WAITING_AGENT,
    ROS_LINK_CONNECTED,
} ros_link_state_t;

typedef struct {
    ros_link_state_t state;
    uint32_t sessions;        /* successful agent sessions since boot */
    uint32_t publish_errors;
    uint32_t cmd_msgs;
    uint32_t pings;        /* quick agent pings (fit between two telemetry ticks) */
    uint32_t ping_fails;   /* quick pings not answered in their window (link health) */
    uint32_t probes;       /* full-length pings sent after 2 s without an answer */
    uint32_t probe_fails;
    uint32_t create_retries; /* entity-creation steps retried (link health) */
    uint32_t rtt_last_ms;  /* last agent ping round trip */
    uint32_t rtt_max_ms;   /* worst agent ping round trip this session */
    bool time_synced;
} ros_bridge_stats_t;

esp_err_t ros_bridge_start(void);
void ros_bridge_get_stats(ros_bridge_stats_t *out);
const char *ros_link_state_name(ros_link_state_t s);

#ifdef __cplusplus
}
#endif
