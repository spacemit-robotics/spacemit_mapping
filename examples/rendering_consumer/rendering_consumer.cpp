// SPDX-License-Identifier: Apache-2.0
/**
 * @file rendering_consumer.cpp
 * @brief Create scene geometry and draw it with a headless renderer.
 */

#include "spacemit_mapping/rendering/renderer.h"

#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv)
{
    using spacemit_mapping::TsdfLayer;
    using spacemit_mapping::rendering::Renderer;
    using spacemit_mapping::rendering::RendererOptions;
    using spacemit_mapping::rendering::SurfacePoints;
    try
    {
        TsdfLayer layer(0.125F);
        auto& block = layer.Allocate({0, 0, 0});
        for (int i = 0; i < 512; ++i)
        {
            block.distance_m[i] = (float(i % 8) - 3.5F) * 0.125F;
            block.weight[i] = block.color_weight[i] = 1;
            block.red[i] = 24;
            block.green[i] = 160;
            block.blue[i] = 240;
        }
        const auto geometry = SurfacePoints(layer, {{0, 0, 0}});
        if (geometry.size() != 1 || geometry.front().vertices.size() != 128)
            throw std::runtime_error("Unexpected surface point selection");
        if (argc == 1)
        {
            std::cout
                << "PASS owned scene points=128; pass --headless or --display to open a device\n";
            return 0;
        }
        const std::string mode(argv[1]);
        if (argc != 2 || (mode != "--headless" && mode != "--display"))
            throw std::invalid_argument("Usage: rendering_consumer [--headless|--display]");
        RendererOptions options;
        options.headless = mode == "--headless";
        options.maximum_blocks = 8;
        Renderer renderer(options);
        renderer.Open();
        renderer.Update(geometry);
        for (int i = 0; i < 120; ++i)
        {
            const auto frame = renderer.Render();
            if (i == 0)
                std::cout << "Borrowed output fd=" << frame.dma_fd << " size=" << frame.width << 'x'
                            << frame.height << " stride=" << frame.stride_bytes << '\n';
            // Consume this frame before a later render reuses its backing buffer.
        }
        std::cout << "PASS scene frames=" << renderer.GetStats().frames << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
