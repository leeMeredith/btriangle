/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 JD Clemon Lee Meredith
 */

#include "btri.h"
#include <math.h>

/* Twice the signed area of triangle (u, v, w). */
static double btri_area2(double ux, double uy,
                         double vx, double vy,
                         double wx, double wy)
{
    return (vx - ux) * (wy - uy) - (wx - ux) * (vy - uy);
}

/* =========================================================
   SHAPE TABLE
   The ONLY place that decides where the eight triangles put their
   corners. Nothing else in the kernel or the Max object knows
   about orientation.

   The six panel triangles were checked against a screenshot of
   all six [panel] settings on 2026-11-12:

   horizontal_direction picks which side the point is on:
     Left to Right  — flat side on the left edge, point on the right
     Right to Left  — flat side on the right edge, point on the left

   vertical_direction picks the height of the point:
     Top to Bottom  — point at the bottom
     Center         — point halfway down
     Bottom to Top  — point at the top

   updown, when not Off, replaces both:
     Up    — flat side on the bottom edge, point at top center
     Down  — flat side on the top edge, point at bottom center
   ========================================================= */

int btri_shape_from_box(double w, double h, long hdir, long vdir,
                        long updown, t_btri_shape *t)
{
    double apex_x, base_x, apex_y;

    if (hdir < BTRI_H_LEFT_TO_RIGHT) hdir = BTRI_H_LEFT_TO_RIGHT;
    if (hdir > BTRI_H_RIGHT_TO_LEFT) hdir = BTRI_H_RIGHT_TO_LEFT;
    if (vdir < BTRI_V_TOP_TO_BOTTOM) vdir = BTRI_V_TOP_TO_BOTTOM;
    if (vdir > BTRI_V_BOTTOM_TO_TOP) vdir = BTRI_V_BOTTOM_TO_TOP;
    if (updown < BTRI_UPDOWN_OFF)    updown = BTRI_UPDOWN_OFF;
    if (updown > BTRI_UPDOWN_DOWN)   updown = BTRI_UPDOWN_DOWN;

    if (updown == BTRI_UPDOWN_UP) {
        t->ax = w * 0.5;  t->ay = 0.0;
        t->bx = 0.0;      t->by = h;
        t->cx = w;        t->cy = h;
        return (w > 0.0 && h > 0.0) ? 1 : 0;
    }
    if (updown == BTRI_UPDOWN_DOWN) {
        t->ax = w * 0.5;  t->ay = h;
        t->bx = 0.0;      t->by = 0.0;
        t->cx = w;        t->cy = 0.0;
        return (w > 0.0 && h > 0.0) ? 1 : 0;
    }

    if (hdir == BTRI_H_LEFT_TO_RIGHT) {
        base_x = 0.0;
        apex_x = w;
    } else {
        base_x = w;
        apex_x = 0.0;
    }

    switch (vdir) {
        case BTRI_V_TOP_TO_BOTTOM: apex_y = h;       break;
        case BTRI_V_BOTTOM_TO_TOP: apex_y = 0.0;     break;
        case BTRI_V_CENTER:
        default:                   apex_y = h * 0.5; break;
    }

    t->ax = apex_x;  t->ay = apex_y;
    t->bx = base_x;  t->by = 0.0;
    t->cx = base_x;  t->cy = h;

    return (w > 0.0 && h > 0.0) ? 1 : 0;
}

/* =========================================================
   RAW WEIGHTS
   ========================================================= */

int btri_weights(const t_btri_shape *t, double px, double py, double w[3])
{
    /* The vertex order in sb is (P, C, A), not (P, A, C). Transposing
     * those two hands a point that is inside the triangle a weight
     * outside 0..1. btri_test.c holds that mutation. */
    double sa = btri_area2(px, py, t->bx, t->by, t->cx, t->cy);  /* opposite A */
    double sb = btri_area2(px, py, t->cx, t->cy, t->ax, t->ay);  /* opposite B */
    double sc = btri_area2(px, py, t->ax, t->ay, t->bx, t->by);  /* opposite C */
    double total = sa + sb + sc;                                 /* == area2(A,B,C) */

    if (fabs(total) < BTRI_EPSILON) {
        w[0] = w[1] = w[2] = 0.0;
        return 0;
    }

    w[0] = sa / total;
    w[1] = sb / total;
    w[2] = sc / total;
    return 1;
}

int btri_inside(const double w[3], double eps)
{
    return w[0] >= -eps && w[1] >= -eps && w[2] >= -eps;
}

/* =========================================================
   PIN TO THE TRIANGLE
   Closest point on a triangle by Voronoi region (Ericson,
   Real-Time Collision Detection, section 5.1.5), in 2D. It works
   for either winding, and each region yields the weights directly,
   so a pinned point on an edge has one weight that is exactly 0
   and a pinned point on a corner has one weight that is exactly 1.
   ========================================================= */

int btri_pin(const t_btri_shape *t, double px, double py,
             double w[3], double *qx, double *qy)
{
    double abx = t->bx - t->ax, aby = t->by - t->ay;
    double acx = t->cx - t->ax, acy = t->cy - t->ay;
    double apx, apy, bpx, bpy, cpx, cpy;
    double d1, d2, d3, d4, d5, d6;
    double va, vb, vc;

    if (fabs(abx * acy - acx * aby) < BTRI_EPSILON) {
        w[0] = w[1] = w[2] = 0.0;
        return 0;
    }

    /* Corner A */
    apx = px - t->ax;  apy = py - t->ay;
    d1 = abx * apx + aby * apy;
    d2 = acx * apx + acy * apy;
    if (d1 <= 0.0 && d2 <= 0.0) {
        w[0] = 1.0;  w[1] = 0.0;  w[2] = 0.0;
        goto done;
    }

    /* Corner B */
    bpx = px - t->bx;  bpy = py - t->by;
    d3 = abx * bpx + aby * bpy;
    d4 = acx * bpx + acy * bpy;
    if (d3 >= 0.0 && d4 <= d3) {
        w[0] = 0.0;  w[1] = 1.0;  w[2] = 0.0;
        goto done;
    }

    /* Edge AB */
    vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        double v = d1 / (d1 - d3);
        w[0] = 1.0 - v;  w[1] = v;  w[2] = 0.0;
        goto done;
    }

    /* Corner C */
    cpx = px - t->cx;  cpy = py - t->cy;
    d5 = abx * cpx + aby * cpy;
    d6 = acx * cpx + acy * cpy;
    if (d6 >= 0.0 && d5 <= d6) {
        w[0] = 0.0;  w[1] = 0.0;  w[2] = 1.0;
        goto done;
    }

    /* Edge AC */
    vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        double v = d2 / (d2 - d6);
        w[0] = 1.0 - v;  w[1] = 0.0;  w[2] = v;
        goto done;
    }

    /* Edge BC */
    va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        double v = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        w[0] = 0.0;  w[1] = 1.0 - v;  w[2] = v;
        goto done;
    }

    /* Interior — the point is its own nearest point. */
    {
        double sum = va + vb + vc;
        w[0] = va / sum;
        w[1] = vb / sum;
        w[2] = vc / sum;
    }

done:
    if (qx) *qx = w[0] * t->ax + w[1] * t->bx + w[2] * t->cx;
    if (qy) *qy = w[0] * t->ay + w[1] * t->by + w[2] * t->cy;
    return 1;
}

/* =========================================================
   SOLVE — the one call the host makes
   ========================================================= */

int btri_solve(const t_btri_shape *t, double px, double py, int clamp,
               double w[3], int *inside, double *qx, double *qy)
{
    double raw[3];
    double pinned[3];

    if (!btri_weights(t, px, py, raw)) {
        w[0] = w[1] = w[2] = 0.0;
        return 0;
    }
    if (!btri_pin(t, px, py, pinned, qx, qy)) {
        w[0] = w[1] = w[2] = 0.0;
        return 0;
    }

    if (inside) *inside = btri_inside(raw, BTRI_EPSILON);

    if (clamp) {
        w[0] = pinned[0];  w[1] = pinned[1];  w[2] = pinned[2];
    } else {
        w[0] = raw[0];     w[1] = raw[1];     w[2] = raw[2];
    }
    return 1;
}
