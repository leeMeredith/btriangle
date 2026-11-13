/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 JD Clemon Lee Meredith
 */

/**
 * btri.h — triangle geometry kernel for btriangle
 *
 * Host-neutral C99. No Max headers, no allocation, no globals.
 * Everything is double precision.
 *
 * THE TRIANGLE
 *   Eight triangles, built from the object's box (width w, height h,
 *   origin top-left, y growing downward).
 *
 *   Six are the ones Max's [panel] draws with shape = Triangle,
 *   chosen by the same two settings panel uses:
 *
 *     horizontal_direction   0 = Left to Right, 1 = Right to Left
 *     vertical_direction     0 = Top to Bottom, 1 = Center,
 *                            2 = Bottom to Top
 *
 *   Two more point up and down, which panel cannot draw as one
 *   object, chosen by a third setting that overrides the other two:
 *
 *     updown                 0 = Off (use the two panel settings),
 *                            1 = Up, 2 = Down
 *
 *   Each of those two is exactly two panel triangles side by side,
 *   each half the width (btri_test.c checks this):
 *     Up   = [Right to Left, Top to Bottom] + [Left to Right, Top to Bottom]
 *     Down = [Right to Left, Bottom to Top] + [Left to Right, Bottom to Top]
 *
 *   A is always the point (the apex). B and C are the two ends of the
 *   flat side opposite it. When the flat side is vertical (the six
 *   panel triangles) B is the upper end and C the lower end. When it
 *   is horizontal (Up and Down) B is the left end and C the right end.
 *
 * WEIGHTS
 *   Each weight is the signed area of the sub-triangle opposite that
 *   vertex, divided by the total. The three always sum to 1.
 *
 * EPSILON
 *   BTRI_EPSILON is 1e-12 and is correct for double only. A float port
 *   must use a precision-dependent value (about 1e-6): float carries
 *   about 1e-8 of rounding noise on products of order 1, and a fused
 *   multiply-subtract (ARM) leaves residue where x86 returns exact
 *   zero. Do not carry 1e-12 into float code.
 */

#pragma once

#define BTRI_EPSILON 1e-12

enum {
    BTRI_H_LEFT_TO_RIGHT = 0,
    BTRI_H_RIGHT_TO_LEFT = 1
};

enum {
    BTRI_V_TOP_TO_BOTTOM = 0,
    BTRI_V_CENTER        = 1,
    BTRI_V_BOTTOM_TO_TOP = 2
};

enum {
    BTRI_UPDOWN_OFF  = 0,
    BTRI_UPDOWN_UP   = 1,
    BTRI_UPDOWN_DOWN = 2
};

typedef struct _btri_shape {
    double ax, ay;   /* A — the point (apex) */
    double bx, by;   /* B — upper (or left) end of the flat side */
    double cx, cy;   /* C — lower (or right) end of the flat side */
} t_btri_shape;

/*
 * Build the triangle for a box of width w and height h.
 * updown, when not Off, overrides hdir and vdir.
 * Out-of-range setting values are clamped to the nearest valid one.
 * Returns 1 on success, 0 if the box is degenerate (w or h not
 * positive); the shape is still written, but must not be used.
 */
int btri_shape_from_box(double w, double h, long hdir, long vdir,
                        long updown, t_btri_shape *t);

/*
 * Raw barycentric weights of (px, py): w[0] = A, w[1] = B, w[2] = C.
 * Outside the triangle one or two weights go negative — that is
 * extrapolation, not an error, and the sum is still 1.
 * Returns 1 on success. Returns 0 and writes zeros if the triangle is
 * degenerate; the caller must not emit those zeros as weights.
 */
int btri_weights(const t_btri_shape *t, double px, double py, double w[3]);

/*
 * 1 if every weight is >= -eps. The edge therefore has thickness eps
 * on both sides: a point outside by less than eps still passes.
 */
int btri_inside(const double w[3], double eps);

/*
 * Nearest point of the (filled) triangle to (px, py), and that
 * point's weights. For a point already inside, the nearest point is
 * the point itself. The weights are always in 0..1 and sum to 1, and
 * they describe a real point — unlike zeroing negative weights and
 * renormalizing, which does not.
 * qx/qy may be NULL. Returns 1 on success, 0 if degenerate.
 */
int btri_pin(const t_btri_shape *t, double px, double py,
             double w[3], double *qx, double *qy);

/*
 * One call for the host. Fills:
 *   w        weights — pinned when clamp != 0, raw when clamp == 0
 *   inside   1/0 for the TRUE point, in both modes
 *   qx, qy   the pinned point (always pinned, in both modes)
 * Any out pointer except w may be NULL.
 * Returns 1 on success, 0 if degenerate (nothing valid written).
 */
int btri_solve(const t_btri_shape *t, double px, double py, int clamp,
               double w[3], int *inside, double *qx, double *qy);
