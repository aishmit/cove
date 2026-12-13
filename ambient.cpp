#include <algorithm>
#include <cmath>
#include <random>

#include "ambient.h"

namespace
{
constexpr float twoPi = 6.28318530718f;
}

// std::mt19937 produces the same sequence on every platform, but std::uniform_real_distribution doesn't
// (libc++ and libstdc++ map bits to floats differently). Map the top 24 bits ourselves so a seed means the
// same motion everywhere.
float Ambient::uniform(float lo, float hi)
{
    return lo + (hi - lo) * static_cast<float>(m_rng() >> 8) / static_cast<float>(1u << 24);
}

Ambient::Ambient(const Fluid& f, std::uint32_t seed)
: gustSpeed(0.02f * std::max(f.w, f.h))   // crosses the screen in ~25-50 s
, dropRadius(0.08f * f.h)
, m_w(f.w), m_h(f.h)
, m_rng(seed)
, m_gu((f.w + 2) * (f.h + 2))
, m_gv((f.w + 2) * (f.h + 2))
{
}

void Ambient::prime(Fluid& f)
{
    newGust(f);
    addGust(f, 1.0f, 1.0f);
    addInk(f, 1.0f);
    m_nextGust = gustEvery;
}

void Ambient::apply(Fluid& f, float t, float dt)
{
    if (t >= m_nextGust)
    {
        newGust(f);
        m_gustStart = t;
        m_nextGust = t + gustEvery;
    }

    // The share of the building gust that falls in this frame: the ramp's progress at the end of the
    // frame minus at the start. Over the whole rise the shares sum to exactly one gust.
    float fraction = 0;
    if (m_gustStart >= 0)
    {
        const float before = std::clamp((t - m_gustStart) / gustRise, 0.0f, 1.0f);
        const float after = std::clamp((t + dt - m_gustStart) / gustRise, 0.0f, 1.0f);
        fraction = after - before;
        if (after >= 1.0f)
            m_gustStart = -1;
    }

    // exp(-rate*dt) makes the calm-down the same per second at any frame rate.
    addGust(f, fraction, std::exp(-calmRate * dt));
    if (fraction > 0)
        addInk(f, fraction);
}

void Ambient::newGust(Fluid& f)
{
    struct Wave { float kx, ky, phase, amp; };
    std::vector<Wave> waves;

    // Long waves (a quarter of the screen and up) make big, slow swirls. One wave's peak speed is amp * k,
    // and a random-phase sum of N waves grows like sqrt(N), so this amp makes the gust's typical speed
    // about gustSpeed.
    const float size = static_cast<float>(std::max(m_w, m_h));
    for (unsigned int n = 0; n < wavesPerGust; n++)
    {
        const float k = twoPi / (uniform(0.25f, 0.8f) * size);
        const float angle = uniform(0.0f, twoPi);
        const float amp = gustSpeed / (k * std::sqrt(static_cast<float>(wavesPerGust)));
        waves.push_back({k * std::cos(angle), k * std::sin(angle), uniform(0.0f, twoPi), amp});
    }

    m_drops.clear();
    for (unsigned int n = 0; n < dropsPerGust; n++)
        m_drops.push_back({uniform(0.1f, 0.9f) * m_w + 0.5f, uniform(0.1f, 0.9f) * m_h + 0.5f,
                           uniform(0.7f, 1.3f) * dropRadius});

    // Evaluated once per gust, not per frame: while it builds up, each frame only adds a fraction of it.
    f.forVelocityRows([&](unsigned int jFirst, unsigned int jLast)
    {
        for (unsigned int j = jFirst; j <= jLast; j++)
            for (unsigned int i = 1; i <= m_w; i++)
            {
                float u = 0, v = 0;
                for (const Wave& wv : waves)
                {
                    const float c = wv.amp * std::cos(wv.kx * i + wv.ky * j + wv.phase);
                    u += wv.ky * c;
                    v -= wv.kx * c;
                }
                m_gu[f.IX(i, j)] = u;
                m_gv[f.IX(i, j)] = v;
            }
    });
}

void Ambient::addGust(Fluid& f, float fraction, float keep)
{
    f.forVelocityRows([&](unsigned int jFirst, unsigned int jLast)
    {
        for (unsigned int j = jFirst; j <= jLast; j++)
            for (unsigned int i = 1; i <= m_w; i++)
            {
                const unsigned int c = f.IX(i, j);
                f.u[c] = f.u[c] * keep + fraction * m_gu[c];
                f.v[c] = f.v[c] * keep + fraction * m_gv[c];
            }
    });
}

// Velocity-grid position -> dye grid: (x - 0.5) * k + 0.5 is the same screen point.
void Ambient::addInk(Fluid& f, float fraction)
{
    const float k = static_cast<float>(f.dyeScale);
    for (const Drop& d : m_drops)
        f.addDye((d.x - 0.5f) * k + 0.5f, (d.y - 0.5f) * k + 0.5f, dropAmount * fraction, d.radius * k);
}
