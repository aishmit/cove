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

    bool showVelocity = false;   // overlay an arrow per patch of screen showing the flow direction

private:
    void drawVelocity(const Fluid& f, sf::RenderTarget& target);

    unsigned int m_scale;                 // screen pixels per dye cell
    sf::Texture m_tex;
    sf::Sprite  m_sprite;                 // must be declared after m_tex
    std::vector<std::uint8_t> m_pixels;   // w*h*4 bytes, allocated once and reused every frame
    sf::VertexArray m_arrows{sf::PrimitiveType::Lines};   // rebuilt each frame, one draw call
};