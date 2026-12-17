/*
 * Motion safety state machine.
 *
 *            cmd                 timeout (no cmd)           wheels stopped
 *   IDLE ---------> ACTIVE -----------------------> STOPPING ------------> IDLE
 *     ^               ^  |                            |
 *     |               +--+---------- cmd -------------+
 *     |
 *     +-- estop released ---- ESTOP <---- estop asserted (from ANY state)
 *     +-- fault cleared ----- FAULT <---- fault raised   (from ANY state but ESTOP)
 *
 * - ACTIVE:   following velocity commands.
 * - STOPPING: command stream lost; controlled deceleration to zero (outputs
 *             stay enabled so the wheels are actively braked, not coasting).
 * - ESTOP:    outputs disabled immediately; latched until explicitly released.
 *             Commands received while in ESTOP are discarded.
 * - FAULT:    outputs disabled; latched until clear_fault() with no active faults.
 *
 * Pure logic, time passed in explicitly -> fully unit-testable on the host.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SAFETY_IDLE = 0,
    SAFETY_ACTIVE,
    SAFETY_STOPPING,
    SAFETY_ESTOP,
    SAFETY_FAULT,
} safety_state_t;

/* Fault bits */
#define SAFETY_FAULT_CONTROL_OVERRUN (1u << 0) /* control loop missed deadlines */
#define SAFETY_FAULT_ENCODER         (1u << 1) /* encoder read failure / implausible */
#define SAFETY_FAULT_DRIVER          (1u << 2) /* motor driver error */
#define SAFETY_FAULT_UNDERVOLTAGE    (1u << 3)

typedef struct {
    uint32_t cmd_timeout_ms;
} safety_config_t;

typedef struct {
    safety_config_t cfg;
    safety_state_t state;
    uint32_t last_cmd_ms;
    uint32_t faults;      /* currently latched fault bits */
    uint32_t transitions; /* number of state changes (diagnostics) */
} safety_fsm_t;

void safety_init(safety_fsm_t *s, const safety_config_t *cfg);

/* A velocity command arrived at now_ms. Returns true if it was accepted. */
bool safety_on_cmd(safety_fsm_t *s, uint32_t now_ms);

void safety_set_estop(safety_fsm_t *s, bool asserted);
void safety_raise_fault(safety_fsm_t *s, uint32_t fault_bits);
/* Returns true if the FSM left FAULT. */
bool safety_clear_fault(safety_fsm_t *s);

/* Periodic evaluation (timeouts, stop detection). */
void safety_tick(safety_fsm_t *s, uint32_t now_ms, bool wheels_stopped);

/* Are motor outputs allowed to be driven? */
static inline bool safety_outputs_enabled(const safety_fsm_t *s)
{
    return s->state == SAFETY_ACTIVE || s->state == SAFETY_STOPPING;
}

/* Should the controller track the commanded twist (vs. a zero target)? */
static inline bool safety_follow_cmd(const safety_fsm_t *s)
{
    return s->state == SAFETY_ACTIVE;
}

const char *safety_state_name(safety_state_t st);

#ifdef __cplusplus
}
#endif
