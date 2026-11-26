#pragma once

#include "jade/b2d/Enums.hpp"
#include "jade/b2d/Rot.hpp"
#include "jade/b2d/Vec2.hpp"

namespace jade::b2d
{
    // Axes the solver is not allowed to move
    struct MotionLocks
    {
        // Block translation along x
        bool linearX{ false };
        // Block translation along y
        bool linearY{ false };
        // Block rotation
        bool angularZ{ false };

        [[nodiscard]] constexpr bool operator==(const MotionLocks&) const noexcept = default;
    };

    struct BodyDef
    {
        // Static, kinematic or dynamic
        BodyType type{ BodyType::Static };
        // Initial world position, set it here instead of moving the body after creation
        Vec2 position{};
        // Initial world rotation
        Rot rotation{};
        // Initial linear velocity (m/s)
        Vec2 linearVelocity{};
        // Initial angular velocity (rad/s)
        float angularVelocity{ 0.0f };
        // Slows linear velocity, makes bodies feel like they float
        float linearDamping{ 0.0f };
        // Slows rotation
        float angularDamping{ 0.0f };
        // Multiplier on world gravity for this body
        float gravityScale{ 1.0f };
        // Speed below which the body may fall asleep (m/s)
        float sleepThreshold{ 0.05f };
        // How far a body may move in one step before continuous collision kicks in, as a fraction of its tunnel risk
        float safetyFactor{ 0.5f };
        // Optional debug name, must outlive the call
        const char* name{ nullptr };
        // Opaque user pointer stored on the body
        void* userData{ nullptr };
        // Axes this body cannot move or rotate on
        MotionLocks motionLocks{};
        // False means the body never sleeps
        bool enableSleep{ true };
        // Start awake instead of asleep
        bool isAwake{ true };
        // Continuous collision against dynamic and kinematic bodies, use sparingly
        bool isBullet{ false };
        // False creates the body disabled, it does not move or collide
        bool isEnabled{ true };
        // Bypass rotation speed limit, only for round things like wheels
        bool allowFastRotation{ false };
        // Faster contacts but may cause ghost collisions on characters
        bool enableContactRecycling{ true };

        [[nodiscard]] static BodyDef Default();

        [[nodiscard]] bool operator==(const BodyDef&) const noexcept = default;
    };
} // namespace jade::b2d
