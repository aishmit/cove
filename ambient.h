#pragma once
#include <cstdint>
#include <random>
#include <vector>

#include "fluid.h"

// Self-running motion for the screen saver, layered under the mouse:
//
//  1. Drift: a slowly changing, divergence-free velocity field (curl of a stream function built from
//     a few long-wavelength sine waves). The fluid is gently steered toward it every frame, so it
//     keeps moving on its own, and relaxes back to it after the mouse disturbs it.
//  2. Stirrers: a few invisible brushes wandering on slow, smooth paths, nudging the flow and
//     leaving a faint, wide trace of dye.
//  3. Ink drops: every few seconds a wide, faint patch of dye fades in at a random spot, so the
//     screen keeps getting new dye without a visible moving source.
//
// Everything random comes from a seeded generator, so the same seed gives the same motion on any
// machine (needed later when peers simulate neighbouring tiles).
class Ambient
{
public:
    Ambient(const Fluid& f, std::uint32_t seed);

    // Call once before the first frame: sets the velocity to the drift field and scatters primeDrops
    // patches of dye, so the screen starts full and already moving.
    void prime(Fluid& f);

    // Steer the velocity toward the drift field, run the stirrers and the ink drops for this frame.
    // t is the time since start in seconds, dt the frame step.
    void apply(Fluid& f, float t, float dt);

    // Tunables, in velocity-grid cells and seconds. Defaults are set from the grid size.
    float driftSpeed;           // typical drift speed, cells/s
    float driftRate = 0.5f;     // how strongly the fluid is pulled toward the drift, per second
    float stirStrength = 0.08f; // how hard a stirrer steers the flow at its centre (0..1)
    float stirRadius;           // stirrer brush radius, velocity cells (wide, so no visible blob)
    float stirDye = 0.002f;     // dye a stirrer adds at its centre per frame (faint)
    float dropEvery = 3.0f;     // average seconds between ink drops
    float dropRadius;           // typical ink drop radius, velocity cells
    float dropAmount = 0.35f;   // total dye a drop adds at its centre
    float dropFadeIn = 1.5f;    // seconds over which a drop's dye is added (no sudden pop)
    unsigned int primeDrops = 110;   // dye patches scattered by prime()

private:
    // One wave of the stream function psi = amp * sin(kx*x + ky*y + omega*t + phase).
    struct Wave { float kx, ky, omega, phase, amp; };

    // A stirrer's path: each coordinate is a sum of two slow sines around the screen centre.
    struct Stirrer { float ax[2], fx[2], px[2], ay[2], fy[2], py[2]; };

    // An ink drop that's still fading in: centre and radius in velocity cells, start time in seconds.
    struct Drop { float x, y, radius, start; };

    float uniform(float lo, float hi);   // seeded, same on every platform

    void driftAt(float x, float y, float t, float& u, float& v) const;
    void steerToDrift(Fluid& f, float t, float alpha);
    void evaluateCoarse(float t);

    unsigned int m_w, m_h;              // velocity grid size
    std::mt19937 m_rng;
    std::vector<Wave> m_waves;
    std::vector<Stirrer> m_stirrers;
    std::vector<Drop> m_drops;
    float m_nextDrop = 0.5f;            // time of the next ink drop

    // Drift evaluated on a coarse grid of control points each frame; cells interpolate between them.
    // Waves are hundreds of cells long, so ~40-cell spacing loses nothing visible.
    unsigned int m_cw, m_ch;
    std::vector<float> m_cu, m_cv;
};
