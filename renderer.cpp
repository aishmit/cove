#include "renderer.h"

Renderer::Renderer(unsigned int w, unsigned int h, unsigned int scale)
: m_tex(sf::Vector2u{w, h})
, m_sprite(m_tex)
{
    m_pixels = std::vector<std::uint8_t>(w * h * 4);
    m_sprite.setScale({float(scale), float(scale)});
}

void Renderer::draw(const Grid& g, sf::RenderTarget& target)
{
    for (size_t i = 0; i < g.w * g.h; i++)
    {
        const float v = std::clamp(g.dye[i], 0.0f, 1.0f);
        m_pixels[i*4 + 0] = (1 - v) * 245 + v * 30;
        m_pixels[i*4 + 1] = (1 - v) * 245 + v * 70;
        m_pixels[i*4 + 2] = (1 - v) * 240 + v * 180;
        m_pixels[i*4 + 3] = 255;
    }
    m_tex.update(m_pixels.data());
    target.draw(m_sprite);

}