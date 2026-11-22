#include <iostream>
#include <SFML/Graphics.hpp>

#include "grid.h"
#include "renderer.h"

constexpr unsigned int W = 200;
constexpr unsigned int H = 100;
constexpr unsigned int S = 4;

int main()
{
    sf::RenderWindow window(sf::VideoMode({W * S, H * S}), "cove"); // S = pixels per cell

    Grid g(W, H);
    Renderer r(W, H, S);

    for (unsigned int x = 0; x < W; x++)
        for (unsigned int y = 0; y < H; y++)
            g.at(x, y) = static_cast<float>(x) / W;

    // every frame:
    while (window.isOpen())
    {
        while (const std::optional ev = window.pollEvent())
            if (ev->is<sf::Event::Closed>()) window.close();

        window.clear();
        r.draw(g, window);
        window.display();
    }

    return 0;
}