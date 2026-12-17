#include "safety_fsm.h"

static void go(safety_fsm_t *s, safety_state_t next)
{
    if (s->state != next) {
        s->state = next;
        s->transitions++;
    }
}

void safety_init(safety_fsm_t *s, const safety_config_t *cfg)
{
    s->cfg = *cfg;
    s->state = SAFETY_IDLE;
    s->last_cmd_ms = 0;
    s->faults = 0;
    s->transitions = 0;
}

bool safety_on_cmd(safety_fsm_t *s, uint32_t now_ms)
{
    switch (s->state) {
    case SAFETY_IDLE:
    case SAFETY_STOPPING:
        go(s, SAFETY_ACTIVE);
        /* fall through */
    case SAFETY_ACTIVE:
        s->last_cmd_ms = now_ms;
        return true;
    case SAFETY_ESTOP:
    case SAFETY_FAULT:
    default:
        return false;
    }
}

void safety_set_estop(safety_fsm_t *s, bool asserted)
{
    if (asserted) {
        go(s, SAFETY_ESTOP);
    } else if (s->state == SAFETY_ESTOP) {
        /* A fault that was raised while in ESTOP takes over on release. */
        go(s, s->faults ? SAFETY_FAULT : SAFETY_IDLE);
    }
}

void safety_raise_fault(safety_fsm_t *s, uint32_t fault_bits)
{
    s->faults |= fault_bits;
    if (s->state != SAFETY_ESTOP) {
        go(s, SAFETY_FAULT);
    }
}

bool safety_clear_fault(safety_fsm_t *s)
{
    s->faults = 0;
    if (s->state == SAFETY_FAULT) {
        go(s, SAFETY_IDLE);
        return true;
    }
    return false;
}

void safety_tick(safety_fsm_t *s, uint32_t now_ms, bool wheels_stopped)
{
    switch (s->state) {
    case SAFETY_ACTIVE:
        /* Unsigned subtraction is wrap-safe across the 49-day uint32 rollover. */
        if ((uint32_t)(now_ms - s->last_cmd_ms) > s->cfg.cmd_timeout_ms) {
            go(s, SAFETY_STOPPING);
        }
        break;
    case SAFETY_STOPPING:
        if (wheels_stopped) {
            go(s, SAFETY_IDLE);
        }
        break;
    default:
        break;
    }
}

const char *safety_state_name(safety_state_t st)
{
    switch (st) {
    case SAFETY_IDLE: return "IDLE";
    case SAFETY_ACTIVE: return "ACTIVE";
    case SAFETY_STOPPING: return "STOPPING";
    case SAFETY_ESTOP: return "ESTOP";
    case SAFETY_FAULT: return "FAULT";
    default: return "?";
    }
}
