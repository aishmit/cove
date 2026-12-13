#pragma once
#include <cstdint>
#include <random>
#include <vector>

#include "fluid.h"

// Self-running motion for the screen saver, layered under the mouse. Three parts:
//
//  1. Drift: a slowly changing, divergence-free velocity field (curl of a stream function built from a
//     few long-wavelength sine waves). It acts as a floor: cells moving slower than the drift are pulled
//     up toward it quickly (driftRate), cells moving faster (mouse, stirrers) are only eased back gently
//     (excessRate). So motion never dies out, and energy you add lingers.
//  2. Stirrers: a few huge, gentle, invisible brushes wandering on slow paths. Velocity only: they bend
//     the currents so the drift never looks too regular.
//  3. Ink: the only ambient dye source, and it is also a floor. Dye is always being lost (dyeFade) and
//     smeared thin (every advection step blends neighbouring cells), so after prime() the average dye
//     level on screen becomes the target, and whenever the level drops below it a wide, soft ink drop
//     fades in at a random spot. The screen stays as rich as it started, with fresh dye replacing old.
//
// Everything random comes from one seeded generator, so a seed gives the same motion on every machine
// (needed later when peers simulate neighbouring tiles).
class Ambient
{
public:
    Ambient(const Fluid& f, std::uint32_t seed);

    // Call once before the first frame: sets the velocity to the drift field, scatters primeDrops ink
    // patches, and records the resulting dye level as the level to maintain.
    void prime(Fluid& f);

    // Run all three parts for this frame. t = seconds since start, dt = frame step.
    void apply(Fluid& f, float t, float dt);

    // Tunables, in velocity-grid cells and seconds. Sizes default to fractions of the grid.
    float driftSpeed;               // typical drift speed, cells/s
    float driftRate = 2.0f;         // pull-up toward the drift for cells slower than it, per second
    float excessRate = 0.15f;       // ease-back for cells faster than the drift, per second (~7 s)

    float stirRadius;               // stirrer radius, velocity cells
    float stirStrength = 0.03f;     // how hard a stirrer steers the flow at its centre (0..1)

    float dropRadius;               // typical ink drop radius, velocity cells
    float dropAmount = 0.5f;        // dye a drop adds at its centre
    float dropFadeIn = 1.5f;        // seconds over which a drop's dye is added (no sudden pop)
    float dropGap = 0.1f;           // minimum seconds between drops
    unsigned int primeDrops = 14;  // ink patches scattered by prime()

private:
    struct Wave { float kx, ky, omega, phase, amp; };            // psi = amp * sin(k.x + omega*t + phase)
    struct Stirrer { float ax[2], fx[2], px[2], ay[2], fy[2], py[2]; };   // path: two sines per axis
    struct Drop { float x, y, radius, start; };                  // velocity cells, seconds

    float uniform(float lo, float hi);                           // seeded, same on every platform

    // 1. Drift
    void driftAt(float x, float y, float t, float& u, float& v) const;
    // Moves each cell toward the drift: by alphaUp if it's slower than the drift, by alphaDown if faster.
    void steerToDrift(Fluid& f, float t, float alphaUp, float alphaDown);

    // 2. Stirrers
    void stir(Fluid& f, float t);

    // 3. Ink
    float dyeLevel(const Fluid& f) const;                        // average dye density (sampled)
    float pendingDye(const Fluid& f, float t) const;             // dye still to come from fading drops
    void addDrop(Fluid& f, float x, float y, float radius, float amount);   // instant splat
    void ink(Fluid& f, float t, float dt);

    unsigned int m_w, m_h;              // velocity grid size
    std::mt19937 m_rng;
    std::vector<Wave> m_waves;
    std::vector<Stirrer> m_stirrers;

    // Drift is evaluated on a coarse grid of control points each frame and interpolated per cell.
    // Waves are hundreds of cells long, so ~40-cell spacing loses nothing visible.
    unsigned int m_cw, m_ch;
    std::vector<float> m_cu, m_cv;

    std::vector<Drop> m_drops;          // drops still fading in
    float m_targetLevel = 0;            // average dye density to maintain (set by prime)
    float m_nextDropAllowed = 0;
};
