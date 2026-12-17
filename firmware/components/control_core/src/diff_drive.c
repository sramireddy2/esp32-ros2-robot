#include "diff_drive.h"

#include <math.h>

float diff_drive_inverse(const diff_drive_geom_t *g, float v, float w, float *wl, float *wr)
{
    const float half = 0.5f * g->track_width;
    float l = (v - w * half) / g->wheel_radius;
    float r = (v + w * half) / g->wheel_radius;

    float scale = 1.0f;
    const float m = fmaxf(fabsf(l), fabsf(r));
    if (g->max_wheel_speed > 0.0f && m > g->max_wheel_speed) {
        scale = g->max_wheel_speed / m;
        l *= scale;
        r *= scale;
    }
    *wl = l;
    *wr = r;
    return scale;
}

void diff_drive_forward(const diff_drive_geom_t *g, float wl, float wr, float *v, float *w)
{
    *v = 0.5f * g->wheel_radius * (wl + wr);
    *w = g->wheel_radius * (wr - wl) / g->track_width;
}

double wrap_angle(double a)
{
    while (a > M_PI) {
        a -= 2.0 * M_PI;
    }
    while (a <= -M_PI) {
        a += 2.0 * M_PI;
    }
    return a;
}

void odom_reset(odom_state_t *o)
{
    o->x = 0.0;
    o->y = 0.0;
    o->theta = 0.0;
    o->v = 0.0f;
    o->w = 0.0f;
    o->distance = 0.0;
}

void odom_update(odom_state_t *o, const diff_drive_geom_t *g,
                 double dphi_l, double dphi_r, float wl, float wr)
{
    const double r = g->wheel_radius;
    const double ds_l = r * dphi_l;
    const double ds_r = r * dphi_r;
    const double ds = 0.5 * (ds_l + ds_r);
    const double dth = (ds_r - ds_l) / g->track_width;

    const double th_mid = o->theta + 0.5 * dth;
    o->x += ds * cos(th_mid);
    o->y += ds * sin(th_mid);
    o->theta = wrap_angle(o->theta + dth);
    o->distance += fabs(ds);

    diff_drive_forward(g, wl, wr, &o->v, &o->w);
}
