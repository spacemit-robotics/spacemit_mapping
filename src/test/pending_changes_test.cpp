// SPDX-License-Identifier: Apache-2.0
/**
 * @file pending_changes_test.cpp
 * @brief Verify bounded delta retention and complete replica recovery after overflow.
 */
#include <spacemit_mapping.h>

#include <iostream>
#include <stdexcept>
#include <vector>

namespace
{
namespace mapping = spacemit_mapping::sdk;

void RequireOverflow(const mapping::Map& map)
{
    try
    {
        map.CaptureChanges();
    }
    catch (const std::logic_error&)
    {
        return;
    }
    throw std::runtime_error("A partial or unbounded change set was returned");
}

void CheckDeltaRecovery()
{
    mapping::MapOptions options;
    options.pending_change_limit = 1;
    mapping::Map producer(options);
    mapping::Map receiver(options);
    mapping::RgbdFrame frame;
    frame.camera = {80, 48, 67, 68, 40, 24};
    const std::vector<float> depth(frame.camera.width * frame.camera.height, 1.5F);
    frame.depth_m = depth.data();
    frame.depth_bytes = depth.size() * sizeof(float);
    frame.depth_stride_bytes = frame.camera.width * sizeof(float);

    const auto stats = producer.Integrate(frame);
    const auto full = producer.CaptureAll();
    if (stats.changed_chunks <= 1 || stats.changed_chunks > full.Size())
        throw std::runtime_error("Integration lost the original change count");
    RequireOverflow(producer);
    receiver.Apply({full});
    RequireOverflow(receiver);
    if (receiver.GetChunkCount() != full.Size())
        throw std::runtime_error("Overflow truncated a map update");

    producer.Clear();
    RequireOverflow(producer);
    receiver.Clear();
    receiver.Apply({producer.CaptureAll()});
    if (receiver.GetChunkCount() != 0 || !receiver.CaptureChanges().IsEmpty())
        throw std::runtime_error("The replacement retained deleted chunks");

    receiver.Apply({full.Select(0)});
    const auto delta = receiver.CaptureChanges();
    if (delta.Size() != 1 || delta.GetInfo(0).key != full.GetInfo(0).key ||
        delta.GetInfo(0).removed)
        throw std::runtime_error("An update exactly at the limit was rejected");
    receiver.Clear();
    if (!receiver.CaptureChanges().GetInfo(0).removed)
        throw std::runtime_error("A deletion at the limit was lost");
}
}  // namespace

int main()
{
    try
    {
        CheckDeltaRecovery();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
