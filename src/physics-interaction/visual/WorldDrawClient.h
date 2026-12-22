#pragma once

#include <cstdint>

namespace rpsui::api::world_draw
{
    struct Publication;
}

namespace rock::world_draw_client
{
    using FrameHandler = void (*)() noexcept;

    bool ensureBound(FrameHandler handler) noexcept;

    bool submit(const rpsui::api::world_draw::Publication& publication) noexcept;
    bool registerMesh(std::uint64_t meshId, const float* positions, std::uint32_t vertexCount,
        const std::uint32_t* indices, std::uint32_t indexCount) noexcept;
    void releaseMesh(std::uint64_t meshId) noexcept;
}
