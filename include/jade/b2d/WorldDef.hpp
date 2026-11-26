#pragma once

#include "jade/b2d/TaskSystem.hpp"
#include "jade/b2d/Vec2.hpp"

#include <memory>

namespace jade::b2d
{
    // Optional pre-allocation hints to avoid run-time allocations
    struct Capacity
    {
        // Expected static shapes
        int staticShapeCount{ 0 };
        // Expected dynamic and kinematic shapes
        int dynamicShapeCount{ 0 };
        // Expected static bodies
        int staticBodyCount{ 0 };
        // Expected dynamic and kinematic bodies
        int dynamicBodyCount{ 0 };
        // Expected contacts
        int contactCount{ 0 };
        // Reserved space for temporary per-step allocations
        int arenaByteCount{ 0 };

        [[nodiscard]] bool operator==(const Capacity&) const noexcept = default;
    };

    struct WorldDef
    {
        // World gravity, no fixed up direction
        Vec2 gravity{ 0.0f, -10.0f };
        // Impacts faster than this (m/s) bounce
        float restitutionThreshold{ 1.0f };
        // Restitution solver passes, more can reduce box spinning
        int restitutionIterations{ 2 };
        // Full contact propagation in the restitution solver, expensive and experimental
        bool enableRestitutionPropagation{ false };
        // Impacts faster than this (m/s) produce hit events
        float hitEventThreshold{ 1.0f };
        // Contact stiffness in cycles per second, higher recovers overlap faster but can jitter
        float contactHertz{ 30.0f };
        // Contact damping, lower recovers overlap faster but more energetically
        float contactDampingRatio{ 10.0f };
        // Cap on overlap recovery speed (m/s)
        float contactSpeed{ 3.0f };
        // Speed limit for any body (m/s)
        float maximumLinearSpeed{ 400.0f };
        // Allow idle bodies to sleep
        bool enableSleep{ true };
        // Continuous collision to stop fast bodies tunneling
        bool enableContinuous{ true };
        // Thread count, overridden by taskSystem when one is given
        int workerCount{ 1 };
        // Optional engine job system, kept alive by the world
        std::shared_ptr<TaskSystem> taskSystem{};
        // Opaque user pointer stored on the world
        void* userData{ nullptr };
        // Optional pre-allocation hints
        Capacity capacity{};

        [[nodiscard]] static WorldDef Default();

        [[nodiscard]] bool operator==(const WorldDef&) const noexcept = default;
    };
} // namespace jade::b2d
