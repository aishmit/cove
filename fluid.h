#pragma once
#include <algorithm>
#include <utility>
#include <vector>

struct Fluid
{
    unsigned int w, h;
    std::vector<float> dye;
    std::vector<float> dyePrev;
    std::vector<float> u;
    std::vector<float> v;


    Fluid(unsigned int p_w, unsigned int p_h)
    : w(p_w), h(p_h)
    , dye((w+2)*(h+2))
    , dyePrev((w+2)*(h+2))
    , u((w+2)*(h+2))
    , v((w+2)*(h+2)) {};

    unsigned int IX(unsigned int x, unsigned int y) const { return y * (w+2) + x; }

    float& at(unsigned int x, unsigned int y) { return dye[IX(x, y)]; };

    void step(float dt)
    {
        std::swap(dye, dyePrev);
        advect(dye, dyePrev, dt);
    }

    void advect(std::vector<float>& dst, const std::vector<float>& src, float dt) const
    {
        const float maxX = w + 0.5f;
        const float maxY = h + 0.5f;

        for (unsigned int y = 1; y <= h; y++)
            for (unsigned int x = 1; x <= w; x++)
            {
                const float px = std::clamp(x - dt * u[IX(x, y)], 0.5f, maxX);
                const float py = std::clamp(y - dt * v[IX(x, y)], 0.5f, maxY);

                const unsigned int i0 = static_cast<unsigned int>(px);
                const unsigned int j0 = static_cast<unsigned int>(py);
                const unsigned int i1 = i0 + 1;
                const unsigned int j1 = j0 + 1;

                const float s1 = px - i0, s0 = 1 - s1;
                const float t1 = py - j0, t0 = 1 - t1;

                dst[IX(x, y)] = s0 * (t0 * src[IX(i0, j0)] + t1 * src[IX(i0, j1)])
                              + s1 * (t0 * src[IX(i1, j0)] + t1 * src[IX(i1, j1)]);
            }
    }
};