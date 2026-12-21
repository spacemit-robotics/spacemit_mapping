// SPDX-License-Identifier: Apache-2.0
/**
 * @file sdk_consumer.cpp
 * @brief Integrate a synthetic depth image and transfer one incremental map snapshot.
 */

#include <spacemit_mapping.h>

#include <cstdint>
#include <iostream>
#include <vector>

namespace mapping = spacemit_mapping::sdk;

int main()
{
    constexpr std::uint32_t kWidth = 80;
    constexpr std::uint32_t kHeight = 48;
    constexpr float kDepthMeters = 1.5F;
    const std::vector<float> depth(kWidth * kHeight, kDepthMeters);

    mapping::RgbdFrame frame;
    frame.timestamp_ns = 1;
    frame.camera = {kWidth, kHeight, 67, 68, kWidth / 2.F, kHeight / 2.F};
    frame.depth_m = depth.data();
    frame.depth_bytes = depth.size() * sizeof(float);
    frame.depth_stride_bytes = kWidth * sizeof(float);

    mapping::Map map;
    const auto stats = map.Integrate(frame);
    const auto snapshot = map.CaptureChanges();
    if (snapshot.IsEmpty() || stats.changed_chunks != snapshot.Size())
    {
        std::cerr << "Expected a non-empty update after integrating a depth frame.\n";
        return 1;
    }

    mapping::Map mirror;
    mirror.Apply({snapshot});
    // The producer may reserve extra chunks. Only changed chunks enter this snapshot.
    if (mirror.GetChunkCount() != snapshot.Size())
    {
        std::cerr << "The receiver did not apply all changes.\n";
        return 1;
    }

    const auto rvv_bit = static_cast<std::uint64_t>(mapping::Capability::kRvvFusion);
    std::cout << "Changed chunks: " << stats.changed_chunks
                << ", RVV fusion: " << ((mapping::GetCapabilities() & rvv_bit) != 0) << '\n';
    return 0;
}
