#pragma once
#include <vector>
#include <SFML/Graphics.hpp>

#include "fluid.h"

class Renderer
{
public:
    Renderer(unsigned int w, unsigned int h, unsigned int scale);
    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    void draw(const Fluid& f, sf::RenderTarget& target);  // colorize + upload + draw
private:
    sf::Texture m_tex;
    sf::Sprite  m_sprite;                 // must be declared after tex_
    std::vector<std::uint8_t> m_pixels;   // w*h*4 bytes, allocated once and reused every frame
};