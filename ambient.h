#pragma once
#include <cstdint>
#include <random>
#include <vector>

#include "fluid.h"

// Self-running motion for the screen saver: random gusts. A gust is a few long sine waves of velocity
// across the whole screen, in random directions and sizes. One arrives at full strength in prime(), then a
// new one every gustEvery seconds, building up over gustRise seconds so it never pops in.
//
// Gusts only add velocity; nothing steers the flow toward a target, so once added the fluid carries and
// bends them on its own. A gentle calm-down (calmRate) on all velocity keeps the total from growing as
// gusts pile up.
//
// Velocity is invisible, so each gust also brings ink: dropsPerGust soft drops at random spots, fading in
// over the same rise, for the gust to carry.
//
// Each wave is the curl of a stream function psi = amp * sin(k.x + phase): (d psi/dy, -d psi/dx). A curl
// has zero divergence, so the pressure step has nothing to undo.
//
// Everything random comes from one seeded generator, so a seed gives the same motion on every machine
// (needed later when peers simulate neighbouring tiles).
class Ambient
{
public:
    Ambient(const Fluid& f, std::uint32_t seed);

    // Optional, before the first frame: adds one gust at full strength, so the fluid starts out moving.
    void prime(Fluid& f);

    // Calm-down plus any gust that's building. t = seconds since start, dt = frame step.
    void apply(Fluid& f, float t, float dt);

    // Tunables, in velocity-grid cells and seconds.
    float gustSpeed;                  // typical speed one gust adds, cells/s
    float gustEvery = 8.0f;           // seconds between gusts
    float gustRise = 3.0f;            // seconds a gust takes to build up
    float calmRate = 0.1f;            // all velocity decays at this rate, per second (~10 s)
    unsigned int wavesPerGust = 4;

    unsigned int dropsPerGust = 3;
    float dropRadius;                 // typical ink drop radius, velocity cells
    float dropAmount = 0.8f;          // dye at a drop's centre once fully faded in

private:
    float uniform(float lo, float hi);                 // seeded, same on every platform
    void newGust(Fluid& f);                            // picks random waves, fills m_gu / m_gv
    void addGust(Fluid& f, float fraction, float keep);   // u = u * keep + fraction * gust
    void addInk(Fluid& f, float fraction);             // fraction of each of the gust's drops

    struct Drop { float x, y, radius; };               // velocity-grid cells

    unsigned int m_w, m_h;              // velocity grid size
    std::mt19937 m_rng;
    std::vector<float> m_gu, m_gv;      // the gust being built up, laid out like Fluid::u / v (IX)
    std::vector<Drop> m_drops;          // the gust's ink drops
    float m_gustStart = -1;             // when the building gust started; < 0 means none is building
    float m_nextGust = 0;               // without prime(), the first gust builds up from t = 0
};
