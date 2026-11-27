#include <algorithm>
#include <cstdint>

#include "renderer.h"

Renderer::Renderer(unsigned int w, unsigned int h, unsigned int scale)
: m_tex(sf::Vector2u{w, h})
, m_sprite(m_tex)
, m_pixels(w * h * 4)
{
    m_tex.setSmooth(true);
    m_sprite.setScale({float(scale), float(scale)});
}

void Renderer::draw(const Fluid& f, sf::RenderTarget& target)
{
    for (unsigned int y = 0; y < f.h; y++)
        for (unsigned int x = 0; x < f.w; x++)
        {
            const float v = std::clamp(f.dye[f.IX(x + 1, y + 1)], 0.0f, 1.0f);
            const std::size_t i = std::size_t(y) * f.w + x;
            m_pixels[i*4 + 0] = (1 - v) * 245 + v * 30;
            m_pixels[i*4 + 1] = (1 - v) * 245 + v * 70;
            m_pixels[i*4 + 2] = (1 - v) * 240 + v * 180;
            m_pixels[i*4 + 3] = 255;
        }
    m_tex.update(m_pixels.data());
    target.draw(m_sprite);

}