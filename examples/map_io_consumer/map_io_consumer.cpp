// SPDX-License-Identifier: Apache-2.0
/**
 * @file map_io_consumer.cpp
 * @brief Round-trip a map archive and transfer a layer to a receiver.
 */

#include "spacemit_mapping/map_io/archive.h"
#include "spacemit_mapping/map_io/block_stream.h"
#include "spacemit_mapping/map_io/ply.h"

#include <iostream>
#include <variant>

int main(int argc, char** argv)
{
    spacemit_mapping::MapSession original(0.1F, spacemit_mapping::MapKind::kOccupancy);
    original.GetOccupancy().Allocate({-1, 2, 3}).log_odds[7] = 1.25F;
    const auto bytes = spacemit_mapping::EncodeMap(original.Snapshot());
    const auto state = std::get<spacemit_mapping::MapState>(spacemit_mapping::DecodeMap(bytes));
    auto restored = spacemit_mapping::MakeMap(state);
    if (restored.GetOccupancy().Find({-1, 2, 3})->log_odds[7] != 1.25F)
        return 1;
    spacemit_mapping::LayerSender sender(1);
    sender.Begin(spacemit_mapping::CaptureAll(original.GetOccupancy()), 1);
    spacemit_mapping::OccupancyLayer received(0.1F);
    spacemit_mapping::LayerReceiver<spacemit_mapping::OccupancyBlock> receiver(received, 1);
    const auto packet = sender.Next(4096);
    if (!packet || !receiver.Apply(*packet))
        return 1;
    sender.Acknowledge(1, 0);
    if (!sender.IsComplete() || received.Find({-1, 2, 3})->log_odds[7] != 1.25F)
        return 1;
    if (argc == 2)
        spacemit_mapping::WriteDistancePly(argv[1], restored.GetDistanceField().Snapshot());
    std::cout << "map archive bytes=" << bytes.size()
                << " restored_blocks=" << restored.GetOccupancy().Size() << '\n';
}
