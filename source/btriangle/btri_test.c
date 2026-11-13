/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 JD Clemon Lee Meredith
 */

/**
 * btri_test.c — standalone tests for the btri kernel. No Max needed.
 *
 * Build and run from this folder:
 *   cc -std=c99 -Wall -Wextra -fsanitize=address,undefined -g btri.c btri_test.c -lm -o btri_test
 *   ./btri_test
 *
 * Exit status is 0 only if every check passes.
 */

#include "btri.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int g_checks = 0;
static int g_fails  = 0;

static void check(int ok, const char *what)
{
    g_checks++;
    if (!ok) {
        g_fails++;
        printf("FAIL  %s\n", what);
    }
}

static int close_to(double a, double b, double tol)
{
    return fabs(a - b) <= tol;
}

/* Mulberry32 — same PRNG the ortho hosts use, so runs are repeatable. */
static unsigned int g_seed = 20261111u;
static double rnd(void)
{
    unsigned int z;
    g_seed += 0x6D2B79F5u;
    z = g_seed;
    z = (z ^ (z >> 15)) * (z | 1u);
    z ^= z + (z ^ (z >> 7)) * (z | 61u);
    z ^= z >> 14;
    return (double)z / 4294967296.0;
}

/* ---------------------------------------------------------
   Independent reference for the nearest point: project onto each
   of the three edges as a clamped segment and keep the closest.
   Shares no code with btri_pin.
   --------------------------------------------------------- */

static void seg_closest(double x0, double y0, double x1, double y1,
                        double px, double py, double *qx, double *qy)
{
    double dx = x1 - x0, dy = y1 - y0;
    double len2 = dx * dx + dy * dy;
    double s = ((px - x0) * dx + (py - y0) * dy) / len2;
    if (s < 0.0) s = 0.0;
    if (s > 1.0) s = 1.0;
    *qx = x0 + s * dx;
    *qy = y0 + s * dy;
}

static void ref_closest(const t_btri_shape *t, double px, double py,
                        double *qx, double *qy)
{
    double w[3];
    double ex[3], ey[3];
    double best = -1.0;
    int i;

    btri_weights(t, px, py, w);
    if (w[0] >= 0.0 && w[1] >= 0.0 && w[2] >= 0.0) {
        *qx = px;  *qy = py;
        return;
    }
    seg_closest(t->ax, t->ay, t->bx, t->by, px, py, &ex[0], &ey[0]);
    seg_closest(t->bx, t->by, t->cx, t->cy, px, py, &ex[1], &ey[1]);
    seg_closest(t->cx, t->cy, t->ax, t->ay, px, py, &ex[2], &ey[2]);
    for (i = 0; i < 3; i++) {
        double d = (ex[i] - px) * (ex[i] - px) + (ey[i] - py) * (ey[i] - py);
        if (best < 0.0 || d < best) {
            best = d;
            *qx = ex[i];  *qy = ey[i];
        }
    }
}

/* The mutation: sb built from (P, A, C) instead of (P, C, A). */
static void mutant_weights(const t_btri_shape *t, double px, double py, double w[3])
{
    double sa = (t->bx - px) * (t->cy - py) - (t->cx - px) * (t->by - py);
    double sb = (t->ax - px) * (t->cy - py) - (t->cx - px) * (t->ay - py);
    double sc = (t->ax - px) * (t->by - py) - (t->bx - px) * (t->ay - py);
    double total = sa + sb + sc;
    w[0] = sa / total;  w[1] = sb / total;  w[2] = sc / total;
}

/* --------------------------------------------------------- */

static void test_shape_table(void)
{
    t_btri_shape t;
    const double W = 200.0, H = 100.0;

    /* Right to Left, Center: the left-pointing triangle. */
    check(btri_shape_from_box(W, H, 1, 1, 0, &t) == 1, "shape RL/Center ok");
    check(t.ax == 0.0 && t.ay == 50.0, "RL/Center: A at left edge, halfway down");
    check(t.bx == W && t.by == 0.0,    "RL/Center: B at top right");
    check(t.cx == W && t.cy == H,      "RL/Center: C at bottom right");

    /* Left to Right, Center: the right-pointing triangle. */
    btri_shape_from_box(W, H, 0, 1, 0, &t);
    check(t.ax == W && t.ay == 50.0,   "LR/Center: A at right edge, halfway down");
    check(t.bx == 0.0 && t.by == 0.0,  "LR/Center: B at top left");
    check(t.cx == 0.0 && t.cy == H,    "LR/Center: C at bottom left");

    /* Vertical setting only moves the point up or down. */
    btri_shape_from_box(W, H, 0, 0, 0, &t);
    check(t.ax == W && t.ay == H,      "LR/TopToBottom: A at bottom right");
    btri_shape_from_box(W, H, 0, 2, 0, &t);
    check(t.ax == W && t.ay == 0.0,    "LR/BottomToTop: A at top right");
    btri_shape_from_box(W, H, 1, 0, 0, &t);
    check(t.ax == 0.0 && t.ay == H,    "RL/TopToBottom: A at bottom left");
    btri_shape_from_box(W, H, 1, 2, 0, &t);
    check(t.ax == 0.0 && t.ay == 0.0,  "RL/BottomToTop: A at top left");

    /* Out-of-range settings clamp instead of misbehaving. */
    btri_shape_from_box(W, H, 9, -4, 0, &t);
    check(t.ax == 0.0 && t.ay == H,    "out-of-range directions clamp");
}

/* Is (px, py) inside an Up or Down triangle exactly when it is inside
 * one of the two half-width panel triangles that make it up? */
static int composes(long updown, long vdir)
{
    const double W = 200.0, H = 100.0;
    t_btri_shape whole, left, right;
    int i;

    btri_shape_from_box(W, H, 0, 0, updown, &whole);
    btri_shape_from_box(W * 0.5, H, BTRI_H_RIGHT_TO_LEFT, vdir, 0, &left);
    btri_shape_from_box(W * 0.5, H, BTRI_H_LEFT_TO_RIGHT, vdir, 0, &right);

    for (i = 0; i < 50000; i++) {
        double px = W * rnd(), py = H * rnd();
        double w[3], wl[3], wr[3];
        int in_whole, in_parts;

        btri_weights(&whole, px, py, w);
        if (fabs(w[0]) < 1e-6 || fabs(w[1]) < 1e-6 || fabs(w[2]) < 1e-6)
            continue;                       /* on an outer edge: either answer is fine */
        in_whole = btri_inside(w, 0.0);

        btri_weights(&left,  px,           py, wl);
        btri_weights(&right, px - W * 0.5, py, wr);   /* right half sits W/2 over */
        in_parts = btri_inside(wl, 1e-9) || btri_inside(wr, 1e-9);

        if (in_whole != in_parts) return 0;
    }
    return 1;
}

static void test_up_down(void)
{
    t_btri_shape t;
    double w[3];
    const double W = 200.0, H = 100.0;

    check(btri_shape_from_box(W, H, 0, 0, BTRI_UPDOWN_UP, &t) == 1, "shape Up ok");
    check(t.ax == 100.0 && t.ay == 0.0, "Up: A at top center");
    check(t.bx == 0.0 && t.by == H,     "Up: B at bottom left");
    check(t.cx == W && t.cy == H,       "Up: C at bottom right");

    btri_shape_from_box(W, H, 1, 2, BTRI_UPDOWN_UP, &t);
    check(t.ax == 100.0 && t.ay == 0.0 && t.bx == 0.0 && t.by == H && t.cx == W && t.cy == H,
          "Up overrides the two panel settings");

    check(btri_shape_from_box(W, H, 0, 0, BTRI_UPDOWN_DOWN, &t) == 1, "shape Down ok");
    check(t.ax == 100.0 && t.ay == H,   "Down: A at bottom center");
    check(t.bx == 0.0 && t.by == 0.0,   "Down: B at top left");
    check(t.cx == W && t.cy == 0.0,     "Down: C at top right");

    btri_shape_from_box(W, H, 0, 0, 9, &t);
    check(t.ax == 100.0 && t.ay == H,   "out-of-range updown clamps to Down");
    btri_shape_from_box(W, H, 0, 0, -3, &t);
    check(t.ax == W && t.ay == H,       "negative updown clamps to Off");

    btri_shape_from_box(W, H, 0, 0, BTRI_UPDOWN_UP, &t);
    btri_weights(&t, 100.0, H, w);
    check(close_to(w[0], 0, 1e-12) && close_to(w[1], 0.5, 1e-12) && close_to(w[2], 0.5, 1e-12),
          "Up: middle of the flat side gives 0 half half");
    btri_weights(&t, 100.0, 0.0, w);
    check(close_to(w[0], 1, 1e-12), "Up: the point gives A = 1");
    btri_weights(&t, 0.0, 0.0, w);
    check(!btri_inside(w, BTRI_EPSILON), "Up: top left box corner is outside");

    check(composes(BTRI_UPDOWN_UP, BTRI_V_TOP_TO_BOTTOM),
          "Up is exactly two panel triangles: RL/TopToBottom + LR/TopToBottom");
    check(composes(BTRI_UPDOWN_DOWN, BTRI_V_BOTTOM_TO_TOP),
          "Down is exactly two panel triangles: RL/BottomToTop + LR/BottomToTop");
    check(!composes(BTRI_UPDOWN_UP, BTRI_V_BOTTOM_TO_TOP),
          "the composition check fails for the wrong pair, so it is a real check");

    check(btri_shape_from_box(0.0, H, 0, 0, BTRI_UPDOWN_UP, &t) == 0, "Up: zero width is degenerate");
}

static void test_known_points(void)
{
    t_btri_shape t;
    double w[3];
    const double W = 200.0, H = 100.0;

    btri_shape_from_box(W, H, 1, 1, 0, &t);   /* left-pointing */

    btri_weights(&t, t.ax, t.ay, w);
    check(close_to(w[0], 1, 1e-12) && close_to(w[1], 0, 1e-12) && close_to(w[2], 0, 1e-12),
          "vertex A gives 1 0 0");
    btri_weights(&t, t.bx, t.by, w);
    check(close_to(w[0], 0, 1e-12) && close_to(w[1], 1, 1e-12) && close_to(w[2], 0, 1e-12),
          "vertex B gives 0 1 0");
    btri_weights(&t, t.cx, t.cy, w);
    check(close_to(w[0], 0, 1e-12) && close_to(w[1], 0, 1e-12) && close_to(w[2], 1, 1e-12),
          "vertex C gives 0 0 1");

    btri_weights(&t, (t.ax + t.bx + t.cx) / 3.0, (t.ay + t.by + t.cy) / 3.0, w);
    check(close_to(w[0], 1.0 / 3, 1e-12) && close_to(w[1], 1.0 / 3, 1e-12) && close_to(w[2], 1.0 / 3, 1e-12),
          "centroid gives thirds");
    check(btri_inside(w, BTRI_EPSILON), "centroid is inside");

    btri_weights(&t, (t.ax + t.bx) / 2.0, (t.ay + t.by) / 2.0, w);
    check(close_to(w[0], 0.5, 1e-12) && close_to(w[1], 0.5, 1e-12) && close_to(w[2], 0, 1e-12),
          "midpoint of AB gives half half zero");
    check(btri_inside(w, BTRI_EPSILON), "point on an edge counts as inside");

    /* Top left corner of the box is outside the left-pointing triangle. */
    btri_weights(&t, 0.0, 0.0, w);
    check(close_to(w[0], 1.0, 1e-12) && close_to(w[1], 0.5, 1e-12) && close_to(w[2], -0.5, 1e-12),
          "raw weights at top left box corner are 1 0.5 -0.5");
    check(close_to(w[0] + w[1] + w[2], 1.0, 1e-12), "raw weights outside still sum to 1");
    check(!btri_inside(w, BTRI_EPSILON), "top left box corner is outside");
}

static void test_mutation(void)
{
    t_btri_shape t;
    double good[3], bad[3];

    btri_shape_from_box(200.0, 100.0, 1, 1, 0, &t);
    btri_weights(&t, 120.0, 55.0, good);
    mutant_weights(&t, 120.0, 55.0, bad);

    check(btri_inside(good, BTRI_EPSILON), "mutation probe point is inside");
    check(good[0] > 0 && good[1] > 0 && good[2] > 0, "correct weights all positive");
    check(bad[0] < 0 || bad[1] < 0 || bad[2] < 0 ||
          bad[0] > 1 || bad[1] > 1 || bad[2] > 1,
          "transposed sb is caught: an inside point gets a weight outside 0..1");
}

static void test_reflection_invariance(void)
{
    /* Mirror the triangle and the point together: weights must not change. */
    t_btri_shape t, m;
    double w1[3], w2[3];
    int i;

    btri_shape_from_box(200.0, 100.0, 1, 1, 0, &t);
    m = t;
    m.ax = 200.0 - t.ax;  m.bx = 200.0 - t.bx;  m.cx = 200.0 - t.cx;

    for (i = 0; i < 2000; i++) {
        double px = -100.0 + 400.0 * rnd();
        double py = -100.0 + 300.0 * rnd();
        btri_weights(&t, px, py, w1);
        btri_weights(&m, 200.0 - px, py, w2);
        if (!(close_to(w1[0], w2[0], 1e-9) && close_to(w1[1], w2[1], 1e-9) && close_to(w1[2], w2[2], 1e-9))) {
            check(0, "weights survive reflection");
            return;
        }
    }
    check(1, "weights survive reflection");
}

static void test_pin_one(const t_btri_shape *t, double span, const char *label)
{
    int i;
    int ok_range = 1, ok_sum = 1, ok_ref = 1, ok_inside_same = 1, ok_point = 1;

    for (i = 0; i < 20000; i++) {
        double px = -span + 3.0 * span * rnd();
        double py = -span + 3.0 * span * rnd();
        double raw[3], w[3], qx, qy, rx, ry;

        btri_weights(t, px, py, raw);
        if (!btri_pin(t, px, py, w, &qx, &qy)) { ok_range = 0; break; }

        if (w[0] < 0.0 || w[1] < 0.0 || w[2] < 0.0 ||
            w[0] > 1.0 || w[1] > 1.0 || w[2] > 1.0) ok_range = 0;
        if (!close_to(w[0] + w[1] + w[2], 1.0, 1e-12)) ok_sum = 0;

        ref_closest(t, px, py, &rx, &ry);
        if (!close_to(qx, rx, 1e-7) || !close_to(qy, ry, 1e-7)) ok_ref = 0;

        /* Strictly inside: pinning must leave the point and weights alone. */
        if (raw[0] > 1e-9 && raw[1] > 1e-9 && raw[2] > 1e-9) {
            if (!close_to(qx, px, 1e-9) || !close_to(qy, py, 1e-9)) ok_point = 0;
            if (!close_to(w[0], raw[0], 1e-9) || !close_to(w[1], raw[1], 1e-9) ||
                !close_to(w[2], raw[2], 1e-9)) ok_inside_same = 0;
        }
    }
    printf("  %s\n", label);
    check(ok_range,       "pinned weights stay in 0..1");
    check(ok_sum,         "pinned weights sum to 1");
    check(ok_ref,         "pinned point matches the independent nearest-point reference");
    check(ok_point,       "pinning leaves an inside point where it is");
    check(ok_inside_same, "pinned and raw weights agree inside");
}

static void test_pin(void)
{
    t_btri_shape t;
    long h, v;
    int i;
    char label[64];

    printf("pin tests, 20000 random points each:\n");
    for (h = 0; h <= 1; h++) {
        for (v = 0; v <= 2; v++) {
            btri_shape_from_box(200.0, 100.0, h, v, 0, &t);
            snprintf(label, sizeof label, "panel triangle h=%ld v=%ld", h, v);
            test_pin_one(&t, 200.0, label);
        }
    }

    btri_shape_from_box(200.0, 100.0, 0, 0, BTRI_UPDOWN_UP, &t);
    test_pin_one(&t, 200.0, "up triangle");
    btri_shape_from_box(200.0, 100.0, 0, 0, BTRI_UPDOWN_DOWN, &t);
    test_pin_one(&t, 200.0, "down triangle");

    /* Arbitrary triangles, both windings. */
    for (i = 0; i < 20; i++) {
        t.ax = 300.0 * rnd();  t.ay = 300.0 * rnd();
        t.bx = 300.0 * rnd();  t.by = 300.0 * rnd();
        t.cx = 300.0 * rnd();  t.cy = 300.0 * rnd();
        if (fabs((t.bx - t.ax) * (t.cy - t.ay) - (t.cx - t.ax) * (t.by - t.ay)) < 500.0) {
            i--;            /* skip slivers */
            continue;
        }
        snprintf(label, sizeof label, "random triangle %d", i + 1);
        test_pin_one(&t, 300.0, label);
    }
}

static void test_no_jump_across_edges(void)
{
    /* Walk straight lines that cross the triangle. Pinned weights must
     * change by no more than a small amount per small step — no jump
     * as the point crosses an edge or leaves a corner. */
    t_btri_shape t;
    int line, ok = 1;

    btri_shape_from_box(200.0, 100.0, 1, 1, 0, &t);

    for (line = 0; line < 500 && ok; line++) {
        double x0 = -150.0 + 500.0 * rnd(), y0 = -150.0 + 400.0 * rnd();
        double x1 = -150.0 + 500.0 * rnd(), y1 = -150.0 + 400.0 * rnd();
        double len = sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
        int steps = (int)(len / 0.01) + 1;
        double prev[3], w[3];
        int s;

        btri_pin(&t, x0, y0, prev, NULL, NULL);
        for (s = 1; s <= steps; s++) {
            double u = (double)s / steps;
            btri_pin(&t, x0 + u * (x1 - x0), y0 + u * (y1 - y0), w, NULL, NULL);
            /* 0.01 px step, shortest altitude 89 px: weight change is
             * bounded near 0.01/89. 0.001 leaves a wide margin. */
            if (fabs(w[0] - prev[0]) > 0.001 || fabs(w[1] - prev[1]) > 0.001 ||
                fabs(w[2] - prev[2]) > 0.001) { ok = 0; break; }
            prev[0] = w[0];  prev[1] = w[1];  prev[2] = w[2];
        }
    }
    check(ok, "pinned weights do not jump crossing an edge or corner");
}

static void test_pin_exact_values(void)
{
    t_btri_shape t;
    double w[3], qx, qy;

    btri_shape_from_box(200.0, 100.0, 1, 1, 0, &t);   /* A(0,50) B(200,0) C(200,100) */

    /* Far left of the point: pins to A exactly. */
    btri_pin(&t, -500.0, 50.0, w, &qx, &qy);
    check(w[0] == 1.0 && w[1] == 0.0 && w[2] == 0.0 && qx == 0.0 && qy == 50.0,
          "far beyond the point pins to A exactly");

    /* Straight right of the flat side: pins onto BC at the same height. */
    btri_pin(&t, 900.0, 25.0, w, &qx, &qy);
    check(w[0] == 0.0 && close_to(w[1], 0.75, 1e-12) && close_to(w[2], 0.25, 1e-12) &&
          close_to(qx, 200.0, 1e-9) && close_to(qy, 25.0, 1e-9),
          "beyond the flat side pins onto BC with A exactly 0");

    /* Beyond the top right corner: pins to B exactly. */
    btri_pin(&t, 400.0, -300.0, w, &qx, &qy);
    check(w[0] == 0.0 && w[1] == 1.0 && w[2] == 0.0, "beyond corner B pins to B exactly");
}

static void test_solve(void)
{
    t_btri_shape t;
    double w[3], qx, qy;
    int inside = -1;

    btri_shape_from_box(200.0, 100.0, 1, 1, 0, &t);

    /* Outside, clamp on. */
    check(btri_solve(&t, 0.0, 0.0, 1, w, &inside, &qx, &qy) == 1, "solve ok (clamp)");
    check(inside == 0, "solve reports outside for the true point, clamp on");
    check(w[0] >= 0 && w[1] >= 0 && w[2] >= 0, "solve clamp weights non-negative");

    /* Outside, clamp off. */
    check(btri_solve(&t, 0.0, 0.0, 0, w, &inside, &qx, &qy) == 1, "solve ok (raw)");
    check(inside == 0, "solve reports outside for the true point, clamp off");
    check(close_to(w[0], 1.0, 1e-12) && close_to(w[1], 0.5, 1e-12) && close_to(w[2], -0.5, 1e-12),
          "solve raw weights are the extrapolated ones");
    {
        double pw[3];
        btri_weights(&t, qx, qy, pw);
        check(btri_inside(pw, 1e-9), "solve always returns a pinned point, even in raw mode");
    }

    /* Inside: both modes agree. */
    {
        double a[3], b[3];
        btri_solve(&t, 120.0, 55.0, 1, a, &inside, NULL, NULL);
        check(inside == 1, "solve reports inside");
        btri_solve(&t, 120.0, 55.0, 0, b, NULL, NULL, NULL);
        check(close_to(a[0], b[0], 1e-12) && close_to(a[1], b[1], 1e-12) && close_to(a[2], b[2], 1e-12),
              "clamp on and off agree for an inside point");
    }
}

static void test_degenerate(void)
{
    t_btri_shape t;
    double w[3] = { 9, 9, 9 };
    int inside = 7;

    check(btri_shape_from_box(0.0, 100.0, 1, 1, 0, &t) == 0, "zero width is degenerate");
    check(btri_weights(&t, 10.0, 10.0, w) == 0, "weights refuse a zero-width triangle");
    check(w[0] == 0.0 && w[1] == 0.0 && w[2] == 0.0, "refused weights are zeroed, not garbage");
    check(btri_pin(&t, 10.0, 10.0, w, NULL, NULL) == 0, "pin refuses a zero-width triangle");
    check(btri_solve(&t, 10.0, 10.0, 1, w, &inside, NULL, NULL) == 0, "solve refuses a zero-width triangle");
    check(inside == 7, "solve leaves the inside flag untouched when it refuses");

    check(btri_shape_from_box(200.0, 0.0, 0, 1, 0, &t) == 0, "zero height is degenerate");
    check(btri_solve(&t, 10.0, 10.0, 0, w, NULL, NULL, NULL) == 0, "solve refuses a zero-height triangle");
    check(btri_shape_from_box(-5.0, 100.0, 0, 1, 0, &t) == 0, "negative width is degenerate");
}

int main(void)
{
    test_shape_table();
    test_up_down();
    test_known_points();
    test_mutation();
    test_reflection_invariance();
    test_pin();
    test_no_jump_across_edges();
    test_pin_exact_values();
    test_solve();
    test_degenerate();

    printf("\n%d checks, %d failed\n", g_checks, g_fails);
    return g_fails ? EXIT_FAILURE : EXIT_SUCCESS;
}
