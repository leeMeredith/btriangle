# btriangle

![The btriangle help patch open in Max](docs/btriangle_0.png)

A Max UI external for spatial event detection and three-way blending inside a triangle.

btriangle reports when a cursor or an incoming coordinate enters or exits a
triangular region, and how much that point belongs to each of the triangle's
three corners. It accepts coordinates from mouse interaction or from external
data sources such as Jitter, OSC, OpenCV, MediaPipe, or custom tracking systems.

It is the triangular sibling of `bbox` and `bcircle`, and works the same way:
place a `panel` for the visuals, place btriangle on top at the same size, and
wire its outlets to your patch. btriangle is invisible when the patch is locked
and shows a dashed outline of its active region when the patch is unlocked.

## The triangle
btriangle has the same two settings `panel` has for its Triangle shape, with
the same names and values, and they make the same six triangles:

* `horizontal_direction` — Left to Right, Right to Left
* `vertical_direction` — Top to Bottom, Center, Bottom to Top

Give btriangle the same two values as the panel underneath it.

It has one more setting, `updown`, for two triangles `panel` cannot draw as a
single object:

* Up — point at the top center, flat side along the bottom
* Down — point at the bottom center, flat side along the top

When `updown` is Up or Down, the two direction settings are ignored. To give
one of these a visual, put two panels side by side, each half the width of
btriangle:

* Up — left panel Right to Left / Top to Bottom, right panel Left to Right / Top to Bottom
* Down — left panel Right to Left / Bottom to Top, right panel Left to Right / Bottom to Top

The three corners are named by role, whichever way the triangle faces:

* **A** — the point of the triangle
* **B** — the upper end of the flat side opposite the point (the left end for Up and Down)
* **C** — the lower end of that flat side (the right end for Up and Down)

## Weights
The weights are three numbers, one per corner, that always add up to 1. At a
corner that corner's weight is 1 and the other two are 0. Halfway along an edge
the two corners on that edge each get 0.5. In the middle all three are equal.
Use them as three gains, three mix amounts, or three preset amounts.

## Features
* Triangular hit region matching any `panel` triangle, plus point-up and point-down
* Three barycentric weights for the tracked point
* Mouse-driven spatial interaction
* Coordinate-stream input via `list x y`
* Enter and exit detection at the true triangular boundary
* Continuous position tracking, pinned to the region
* Multiple coordinate spaces: Local, Patcher, Screen
* Motion follower output: position, weights, velocity, acceleration, angle, moving / stopped
* Named send/receive integration
* Host-neutral geometry kernel (`btri`) with a standalone test suite

## Quick Start
1. Install `btriangle.mxo` into your Max Packages or search path.
2. Create a `panel`, set its shape to Triangle.
3. Create a `btriangle` object on top of it at the same size.
4. Set btriangle's `horizontal_direction` and `vertical_direction` to match the panel.
5. Connect the outlets to your patch logic.

Outlet 0 outputs:
* `1` when a point enters the region
* `0` when a point exits the region

Outlet 1 outputs:
* `x y` coordinates of the tracked point

Outlet 2 outputs tagged follower messages (use `route` to separate):
* `pos x y` — smoothed position in the selected coordinate space
* `weights a b c` — weights of the smoothed position
* `vel vx vy` — velocity
* `accel ax ay` — acceleration
* `angle rad` — direction of travel
* `moving 0/1` — only when the moving state changes

Outlet 3 outputs:
* `a b c` — the three weights of the tracked point

Outlets 0, 1 and 2 are the same as on `bbox` and `bcircle`. Outlet 3 fires
whenever outlets 0 and 1 fire, and before them.

## Input Modes
### Mouse Mode
btriangle tracks the mouse cursor automatically.

### List Mode
Send coordinates directly:

    [list x y]

Send `0` to the right inlet to select list mode, `1` for mouse mode.

## Attributes
### horizontal_direction / vertical_direction
The shape of the triangle. Same names and values as `panel`.

### updown
Off, Up, or Down. Up and Down point the triangle up or down and override the
two direction settings.

### clamp
What the weights do when the point is outside the triangle.
* On (default) — the weights are those of the nearest point on the triangle. They stay between 0 and 1.
* Off — the weights are extrapolated past the edge. One or two of them go negative.

The weights add up to 1 either way, and outlet 0 reports outside either way.

### coordspace
Select the coordinate system reported by outlet 1.
* Local
* Patcher
* Screen

### continuous
When enabled, btriangle continuously outputs while inside the region.
When disabled, btriangle outputs only on enter/exit transitions.

### follow
Follower mode:
* Off
* Inside — runs only within the region, coasting to a stop on exit
* Both — runs everywhere, including outside the triangle

Provides smoothed motion data on outlet 2. To get weights continuously while
the point is outside the triangle, use Both.

### catchup
Smoothing strength, 0 to 1.

### threshold
Speed below which the follower is considered stopped.

### movingframes / stoppedframes
Hysteresis for the moving flag, in consecutive frames.

### sendname
Name of a `receive` object to broadcast the inside/outside state to.

## Building
btriangle is built using the Cycling '74 Max SDK and CMake.

    cmake -G Xcode -B build
    cmake --build build --config Release

On Apple Silicon, codesign after every build:

    codesign --force --deep -s - externals/btriangle.mxo

The geometry kernel has its own tests, which need no Max:

    cd source/btriangle
    cc -std=c99 -Wall -Wextra -fsanitize=address,undefined -g btri.c btri_test.c -lm -o btri_test
    ./btri_test

## Related
* `bbox` — the rectangular sibling
* `bcircle` — the elliptical sibling, with a polar follower

## License
btriangle is released under the MIT License.
Copyright (c) 2026 JD Clemon Lee Meredith
