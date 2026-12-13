#pragma once
#include <array>
#include <cstdint>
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

    void buildPalette();

    unsigned int m_scale;                 // screen pixels per dye cell
    // Lookup tables, 256 steps each, built once so each pixel does two lookups instead of exp() and a
    // gradient search. m_ramp: speed (normalized) -> ink colour. m_opacity: dye density -> how much ink
    // shows over the background, after the tone curve.
    std::array<std::array<float, 3>, 256> m_ramp{};
    std::array<float, 256> m_opacity{};
    std::vector<float> m_speed;           // |velocity| per velocity cell, incl. border, refreshed each frame
    float m_refSpeed = 0;                 // smoothed average speed: the middle of the colour ramp
    sf::Texture m_tex;
    sf::Sprite  m_sprite;                 // must be declared after m_tex
    std::vector<std::uint8_t> m_pixels;   // w*h*4 bytes, allocated once and reused every frame
    sf::VertexArray m_arrows{sf::PrimitiveType::Lines};   // rebuilt each frame, one draw call
};