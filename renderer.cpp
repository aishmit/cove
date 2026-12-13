#include <algorithm>
#include <cmath>
#include <cstdint>

#include "renderer.h"

Renderer::Renderer(unsigned int w, unsigned int h, unsigned int scale)
: m_scale(scale)
, m_tex(sf::Vector2u{w, h})
, m_sprite(m_tex)
, m_pixels(w * h * 4)
{
    m_tex.setSmooth(true);
    m_sprite.setScale({float(scale), float(scale)});
    buildPalette();
}

namespace
{
// Background the ink sits on.
constexpr float bgR = 245, bgG = 245, bgB = 240;
}

// Ink colour comes from how fast the fluid moves there, on a cold-to-hot ramp: slow is a cold red, then
// purple and blue, and the fastest flow is a hot, bright cyan. How much ink shows comes from the dye, through
// a tone curve (1 - e^(-k d)) / (1 - e^(-k)): advection smears dye into thin, wide patches, and the curve
// lifts those so they still read as colour.
void Renderer::buildPalette()
{
    struct Stop { float at, r, g, b; };
    constexpr Stop stops[] = {
        {0.00f, 200,  40,  60},    // cold: red
        {0.35f, 170,  70, 200},    // purple
        {0.65f,  60, 100, 240},    // blue
        {1.00f,  60, 220, 255},    // hot: bright cyan
    };
    constexpr std::size_t stopCount = sizeof(stops) / sizeof(stops[0]);
    constexpr float contrast = 3.0f;   // tone curve strength: higher makes thin dye stronger (0 = linear)

    for (std::size_t n = 0; n < m_ramp.size(); n++)
    {
        const float t = float(n) / float(m_ramp.size() - 1);

        std::size_t s = 1;
        while (s < stopCount - 1 && t > stops[s].at)
            s++;
        const Stop& a = stops[s - 1];
        const Stop& b = stops[s];
        const float k = std::clamp((t - a.at) / (b.at - a.at), 0.0f, 1.0f);
        m_ramp[n] = {a.r + (b.r - a.r) * k, a.g + (b.g - a.g) * k, a.b + (b.b - a.b) * k};

        m_opacity[n] = (1 - std::exp(-contrast * t)) / (1 - std::exp(-contrast));
    }
}

void Renderer::draw(const Fluid& f, sf::RenderTarget& target)
{
    // Speed per velocity cell (border cells too, so interpolation near the edges has neighbours), and the
    // frame's average. The ramp is centred on a smoothed average rather than a fixed speed, so it adapts
    // to the drift and the mouse without tuning, and the smoothing stops the whole screen flickering when
    // one frame is faster.
    const unsigned int vw = f.w + 2, vh = f.h + 2;
    m_speed.resize(std::size_t(vw) * vh);
    double sum = 0;
    for (std::size_t c = 0; c < m_speed.size(); c++)
    {
        m_speed[c] = std::sqrt(f.u[c] * f.u[c] + f.v[c] * f.v[c]);
        sum += m_speed[c];
    }
    const float frameAvg = static_cast<float>(sum / m_speed.size());
    m_refSpeed = m_refSpeed > 0 ? m_refSpeed + (frameAvg - m_refSpeed) * 0.05f : frameAvg;
    const float invRef = 1.0f / std::max(m_refSpeed, 1e-6f);

    // One pixel per dye cell (the dye grid can be finer than the velocity grid). Dye cell x+1 is centred
    // at velocity-grid position (x + 0.5) / K + 0.5; speed there is interpolated from the 4 nearest cells.
    const float invK = 1.0f / float(f.dyeScale);
    for (unsigned int y = 0; y < f.dh; y++)
    {
        const float gy = (y + 0.5f) * invK + 0.5f;
        const unsigned int j0 = std::min(f.h, static_cast<unsigned int>(gy));
        const float ty = gy - j0;
        for (unsigned int x = 0; x < f.dw; x++)
        {
            const float gx = (x + 0.5f) * invK + 0.5f;
            const unsigned int i0 = std::min(f.w, static_cast<unsigned int>(gx));
            const float tx = gx - i0;
            const std::size_t c = std::size_t(j0) * vw + i0;
            const float speed = (1 - ty) * ((1 - tx) * m_speed[c] + tx * m_speed[c + 1])
                              + ty * ((1 - tx) * m_speed[c + vw] + tx * m_speed[c + vw + 1]);

            // Average speed lands mid-ramp (purple); s/(1+s) squeezes any speed into 0..1.
            const float r = speed * invRef;
            const auto& ink = m_ramp[static_cast<std::size_t>(r / (1 + r) * 255.0f + 0.5f)];

            const float d = std::clamp(f.dye[f.IXd(x + 1, y + 1)], 0.0f, 1.0f);
            const float a = m_opacity[static_cast<std::size_t>(d * 255.0f + 0.5f)];

            const std::size_t i = std::size_t(y) * f.dw + x;
            m_pixels[i*4 + 0] = static_cast<std::uint8_t>(bgR + (ink[0] - bgR) * a);
            m_pixels[i*4 + 1] = static_cast<std::uint8_t>(bgG + (ink[1] - bgG) * a);
            m_pixels[i*4 + 2] = static_cast<std::uint8_t>(bgB + (ink[2] - bgB) * a);
            m_pixels[i*4 + 3] = 255;
        }
    }
    m_tex.update(m_pixels.data());
    target.draw(m_sprite);

    if (showVelocity)
        drawVelocity(f, target);

}

// One arrow every `spacing` screen pixels, pointing along the velocity of the velocity cell
// underneath it. Lengths are relative to the fastest arrow this frame, on a square-root scale so
// slow regions still show a visible direction. Screen y points down, and so does the grid's y,
// so (u, v) maps straight onto screen space.
void Renderer::drawVelocity(const Fluid& f, sf::RenderTarget& target)
{
    constexpr float spacing = 40.0f;                       // screen pixels between arrows
    const sf::Color colour(200, 30, 30, 220);
    const float cellPx = float(m_scale * f.dyeScale);      // screen pixels per velocity cell
    const float screenW = f.dw * float(m_scale), screenH = f.dh * float(m_scale);

    // Velocity cell under a screen point (1-based interior indices).
    const auto cellAt = [&](float sx, float sy)
    {
        const unsigned int i = std::min(f.w, 1 + static_cast<unsigned int>(sx / cellPx));
        const unsigned int j = std::min(f.h, 1 + static_cast<unsigned int>(sy / cellPx));
        return f.IX(i, j);
    };

    float maxSpeed = 1e-6f;
    for (float sy = spacing / 2; sy < screenH; sy += spacing)
        for (float sx = spacing / 2; sx < screenW; sx += spacing)
        {
            const unsigned int c = cellAt(sx, sy);
            maxSpeed = std::max(maxSpeed, std::hypot(f.u[c], f.v[c]));
        }

    m_arrows.clear();
    for (float sy = spacing / 2; sy < screenH; sy += spacing)
        for (float sx = spacing / 2; sx < screenW; sx += spacing)
        {
            const unsigned int c = cellAt(sx, sy);
            const float speed = std::hypot(f.u[c], f.v[c]);
            if (speed < 1e-6f)
                continue;
            const float dx = f.u[c] / speed, dy = f.v[c] / speed;    // unit direction
            const float len = 0.9f * spacing * std::sqrt(speed / maxSpeed);

            // Shaft centred on the sample point, plus two head strokes angled back from the tip.
            const sf::Vector2f tail(sx - dx * len / 2, sy - dy * len / 2);
            const sf::Vector2f tip(sx + dx * len / 2, sy + dy * len / 2);
            const float head = std::min(8.0f, 0.4f * len);
            constexpr float c30 = 0.866f, s30 = 0.5f;               // head strokes at +-30 degrees
            const sf::Vector2f left(tip.x - head * (dx * c30 - dy * s30), tip.y - head * (dy * c30 + dx * s30));
            const sf::Vector2f right(tip.x - head * (dx * c30 + dy * s30), tip.y - head * (dy * c30 - dx * s30));

            m_arrows.append(sf::Vertex{tail, colour});
            m_arrows.append(sf::Vertex{tip, colour});
            m_arrows.append(sf::Vertex{tip, colour});
            m_arrows.append(sf::Vertex{left, colour});
            m_arrows.append(sf::Vertex{tip, colour});
            m_arrows.append(sf::Vertex{right, colour});
        }
    target.draw(m_arrows);
}
