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
}

void Renderer::draw(const Fluid& f, sf::RenderTarget& target)
{
    // One pixel per dye cell (the dye grid can be finer than the velocity grid).
    for (unsigned int y = 0; y < f.dh; y++)
        for (unsigned int x = 0; x < f.dw; x++)
        {
            const float v = std::clamp(f.dye[f.IXd(x + 1, y + 1)], 0.0f, 1.0f);
            const std::size_t i = std::size_t(y) * f.dw + x;
            m_pixels[i*4 + 0] = (1 - v) * 245 + v * 30;
            m_pixels[i*4 + 1] = (1 - v) * 245 + v * 70;
            m_pixels[i*4 + 2] = (1 - v) * 240 + v * 180;
            m_pixels[i*4 + 3] = 255;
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
