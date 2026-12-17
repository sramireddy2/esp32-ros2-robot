/*
 * Rate limiter: moves `current` towards `target` by at most max_rate * dt.
 * Used to turn step velocity commands into acceleration-limited references.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

static inline float slew_step(float current, float target, float max_rate, float dt)
{
    const float max_delta = max_rate * dt;
    const float delta = target - current;
    if (max_rate <= 0.0f) {
        return target;
    }
    if (delta > max_delta) {
        return current + max_delta;
    }
    if (delta < -max_delta) {
        return current - max_delta;
    }
    return target;
}

#ifdef __cplusplus
}
#endif
