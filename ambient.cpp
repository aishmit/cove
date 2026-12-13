#include <algorithm>
#include <cmath>
#include <random>

#include "ambient.h"

namespace
{
constexpr float pi = 3.14159265359f;
constexpr float twoPi = 2.0f * pi;
constexpr unsigned int waveCount = 6;
constexpr unsigned int stirrerCount = 3;
constexpr unsigned int levelSampleStep = 4;   // dyeLevel() reads every 4th cell in each direction
}

// std::mt19937 produces the same sequence on every platform, but std::uniform_real_distribution doesn't
// (libc++ and libstdc++ map bits to floats differently). Map the top 24 bits ourselves so a seed means the
// same motion everywhere.
float Ambient::uniform(float lo, float hi)
{
    return lo + (hi - lo) * static_cast<float>(m_rng() >> 8) / static_cast<float>(1u << 24);
}

Ambient::Ambient(const Fluid& f, std::uint32_t seed)
: driftSpeed(0.02f * std::max(f.w, f.h))   // crosses the screen in ~25-50 s
, stirRadius(0.15f * f.h)
, dropRadius(0.08f * f.h)
, m_w(f.w), m_h(f.h)
, m_rng(seed)
, m_cw(65)
, m_ch(std::max(2u, static_cast<unsigned int>(std::lround(64.0f * f.h / f.w))) + 1)
, m_cu(m_cw * m_ch), m_cv(m_cw * m_ch)
{
    // Long waves (a third of the screen and up) make big, slow swirls. Unit amplitude per wave:
    // driftSpeed scales the sum when it's evaluated.
    const float size = static_cast<float>(std::max(m_w, m_h));
    for (unsigned int n = 0; n < waveCount; n++)
    {
        const float k = twoPi / (uniform(0.35f, 0.9f) * size);
        const float angle = uniform(0.0f, twoPi);
        const float omega = uniform(0.03f, 0.12f) * (uniform(0.0f, 1.0f) < 0.5f ? -1.0f : 1.0f);
        // One wave's velocity is amp * k; the random-phase sum of N waves grows like sqrt(N).
        const float amp = 1.0f / (k * std::sqrt(static_cast<float>(waveCount)));
        m_waves.push_back({k * std::cos(angle), k * std::sin(angle), omega, uniform(0.0f, twoPi), amp});
    }

    // Each stirrer's coordinate = centre + a big slow sine + a small faster one: stays in ~5..95%.
    for (unsigned int n = 0; n < stirrerCount; n++)
    {
        Stirrer s;
        s.ax[0] = uniform(0.25f, 0.35f) * m_w;  s.fx[0] = uniform(0.04f, 0.09f);  s.px[0] = uniform(0.0f, twoPi);
        s.ax[1] = uniform(0.05f, 0.10f) * m_w;  s.fx[1] = uniform(0.10f, 0.25f);  s.px[1] = uniform(0.0f, twoPi);
        s.ay[0] = uniform(0.25f, 0.35f) * m_h;  s.fy[0] = uniform(0.04f, 0.09f);  s.py[0] = uniform(0.0f, twoPi);
        s.ay[1] = uniform(0.05f, 0.10f) * m_h;  s.fy[1] = uniform(0.10f, 0.25f);  s.py[1] = uniform(0.0f, twoPi);
        m_stirrers.push_back(s);
    }
}

void Ambient::prime(Fluid& f)
{
    steerToDrift(f, 0.0f, 1.0f, 1.0f);   // start exactly on the drift: already moving

    for (unsigned int n = 0; n < primeDrops; n++)
        addDrop(f, uniform(0.05f, 0.95f) * m_w + 0.5f, uniform(0.05f, 0.95f) * m_h + 0.5f,
                uniform(0.8f, 2.0f) * dropRadius, uniform(0.3f, 0.7f));

    m_targetLevel = dyeLevel(f);   // keep the screen this rich from now on
}

void Ambient::apply(Fluid& f, float t, float dt)
{
    // Drift as a floor. 1 - exp(-rate*dt) makes each pull the same per second at any frame rate.
    steerToDrift(f, t, 1.0f - std::exp(-driftRate * dt), 1.0f - std::exp(-excessRate * dt));
    stir(f, t);
    ink(f, t, dt);
}

// ---- 1. Drift -------------------------------------------------------------------------------------

// Velocity = curl of the stream function psi: (d psi / dy, -d psi / dx). A curl has zero divergence by
// construction, so the drift is pure swirl and the pressure step has nothing to undo.
void Ambient::driftAt(float x, float y, float t, float& u, float& v) const
{
    u = 0;
    v = 0;
    for (const Wave& wv : m_waves)
    {
        const float c = wv.amp * std::cos(wv.kx * x + wv.ky * y + wv.omega * t + wv.phase);
        u += wv.ky * c;
        v -= wv.kx * c;
    }
    u *= driftSpeed;
    v *= driftSpeed;
}

// Evaluates the drift at the coarse control points, then moves every velocity cell toward the interpolated
// value: by alphaUp if the cell is slower than the drift there, by alphaDown if it's faster. Control point
// (a, b) sits at (0.5 + a*w/(cw-1), 0.5 + b*h/(ch-1)), so the coarse grid spans the whole interior.
void Ambient::steerToDrift(Fluid& f, float t, float alphaUp, float alphaDown)
{
    for (unsigned int b = 0; b < m_ch; b++)
        for (unsigned int a = 0; a < m_cw; a++)
            driftAt(0.5f + a * static_cast<float>(m_w) / (m_cw - 1), 0.5f + b * static_cast<float>(m_h) / (m_ch - 1),
                    t, m_cu[b * m_cw + a], m_cv[b * m_cw + a]);

    const float sx = static_cast<float>(m_cw - 1) / m_w;   // cells -> coarse grid units
    const float sy = static_cast<float>(m_ch - 1) / m_h;
    f.forVelocityRows([&](unsigned int jFirst, unsigned int jLast)
    {
        for (unsigned int j = jFirst; j <= jLast; j++)
        {
            const float gy = (j - 0.5f) * sy;
            const unsigned int b0 = std::min(m_ch - 2, static_cast<unsigned int>(gy));
            const float ty = gy - b0;
            for (unsigned int i = 1; i <= m_w; i++)
            {
                const float gx = (i - 0.5f) * sx;
                const unsigned int a0 = std::min(m_cw - 2, static_cast<unsigned int>(gx));
                const float tx = gx - a0;
                const unsigned int c = b0 * m_cw + a0;
                const float du = (1 - ty) * ((1 - tx) * m_cu[c] + tx * m_cu[c + 1])
                               + ty * ((1 - tx) * m_cu[c + m_cw] + tx * m_cu[c + m_cw + 1]);
                const float dv = (1 - ty) * ((1 - tx) * m_cv[c] + tx * m_cv[c + 1])
                               + ty * ((1 - tx) * m_cv[c + m_cw] + tx * m_cv[c + m_cw + 1]);
                float& u = f.u[f.IX(i, j)];
                float& v = f.v[f.IX(i, j)];
                const float alpha = (u * u + v * v <= du * du + dv * dv) ? alphaUp : alphaDown;
                u += (du - u) * alpha;
                v += (dv - v) * alpha;
            }
        }
    });
}

// ---- 2. Stirrers ----------------------------------------------------------------------------------

// Position on the path and its exact time derivative (the stirrer's own velocity).
void Ambient::stir(Fluid& f, float t)
{
    for (const Stirrer& s : m_stirrers)
    {
        float x = 0.5f + 0.5f * m_w, y = 0.5f + 0.5f * m_h, vx = 0, vy = 0;
        for (int n = 0; n < 2; n++)
        {
            x  += s.ax[n] * std::sin(s.fx[n] * t + s.px[n]);
            vx += s.ax[n] * s.fx[n] * std::cos(s.fx[n] * t + s.px[n]);
            y  += s.ay[n] * std::sin(s.fy[n] * t + s.py[n]);
            vy += s.ay[n] * s.fy[n] * std::cos(s.fy[n] * t + s.py[n]);
        }
        f.pushVelocity(x, y, vx, vy, stirRadius, stirStrength);
    }
}

// ---- 3. Ink ---------------------------------------------------------------------------------------

// Average dye density on screen, from every 4th cell in each direction: 1/16 of the cost, and dye
// patches are far wider than 4 cells, so the estimate is plenty for a level controller.
float Ambient::dyeLevel(const Fluid& f) const
{
    double sum = 0;
    unsigned int count = 0;
    for (unsigned int y = 1; y <= f.dh; y += levelSampleStep)
        for (unsigned int x = 1; x <= f.dw; x += levelSampleStep)
        {
            sum += f.dye[f.IXd(x, y)];
            count++;
        }
    return count ? static_cast<float>(sum / count) : 0.0f;
}

// Dye that drops still fading in will add, as average density over the screen. A Gaussian splat
// exp(-d^2/r^2) of height A adds A * pi * r^2 in total. Counting it stops the controller from launching a
// burst of drops while the first ones are still arriving.
float Ambient::pendingDye(const Fluid& f, float t) const
{
    const float k = static_cast<float>(f.dyeScale);
    float pending = 0;
    for (const Drop& d : m_drops)
    {
        const float remaining = 1.0f - std::clamp((t - d.start) / dropFadeIn, 0.0f, 1.0f);
        pending += remaining * dropAmount * pi * (d.radius * k) * (d.radius * k);
    }
    return pending / (static_cast<float>(f.dw) * f.dh);
}

// Instant splat at a velocity-grid position, converted to the dye grid: (x - 0.5) * k + 0.5 is the same
// screen point.
void Ambient::addDrop(Fluid& f, float x, float y, float radius, float amount)
{
    const float k = static_cast<float>(f.dyeScale);
    f.addDye((x - 0.5f) * k + 0.5f, (y - 0.5f) * k + 0.5f, amount, radius * k);
}

void Ambient::ink(Fluid& f, float t, float dt)
{
    // Below target (counting dye already on its way)? Start a new drop, at most one per dropGap.
    if (t >= m_nextDropAllowed && dyeLevel(f) + pendingDye(f, t) < m_targetLevel)
    {
        m_drops.push_back({uniform(0.1f, 0.9f) * m_w + 0.5f, uniform(0.1f, 0.9f) * m_h + 0.5f,
                           uniform(0.7f, 1.3f) * dropRadius, t});
        m_nextDropAllowed = t + dropGap;
    }

    // Fade each active drop in: an equal share of its dye every frame for dropFadeIn seconds.
    const float perFrame = dropAmount * dt / dropFadeIn;
    for (const Drop& d : m_drops)
        addDrop(f, d.x, d.y, d.radius, perFrame);
    std::erase_if(m_drops, [&](const Drop& d) { return t - d.start >= dropFadeIn; });
}
