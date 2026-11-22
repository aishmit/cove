#include <vector>
#include <SFML/Graphics.hpp>

#include "grid.h"

class Renderer
{
public:
    Renderer(unsigned int w, unsigned int h, unsigned int scale);
    void draw(const Grid& g, sf::RenderTarget& target);  // colorize + upload + draw
private:
    std::vector<std::uint8_t> m_pixels;   // w*h*4 bytes, allocated once and reused every frame
    sf::Texture m_tex;
    sf::Sprite  m_sprite;                 // must be declared after tex_
};