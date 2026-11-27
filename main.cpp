#include <cmath>

#include <SFML/Graphics.hpp>

#include "fluid.h"
#include "renderer.h"

constexpr unsigned int W = 200;
constexpr unsigned int H = 100;
constexpr unsigned int S = 4; // pixels per cell
constexpr unsigned int FPS = 60;

int main()
{
    sf::RenderWindow window(sf::VideoMode({W * S, H * S}), "cove");
    window.setFramerateLimit(FPS);   // matches the fixed dt below

    Fluid f(W, H);
    Renderer r(W, H, S);

    const float cx = W / 4.0f, cy = H / 2.0f, r2 = 15.0f * 15.0f;
    for (unsigned int y = 1; y <= H; y++)
        for (unsigned int x = 1; x <= W; x++)
        {
            const float dx = static_cast<float>(x) - cx;
            const float dy = static_cast<float>(y) - cy;
            f.at(x, y) = std::exp(-(dx * dx + dy * dy) / r2);
            f.u[f.IX(x, y)] = 20.0f;   // cells per second
        }

    // every frame:
    while (window.isOpen())
    {
        while (const std::optional ev = window.pollEvent())
            if (ev->is<sf::Event::Closed>()) window.close();

        f.step(1.0f / FPS);

        window.clear();
        r.draw(f, window);
        window.display();
    }

    return 0;
}