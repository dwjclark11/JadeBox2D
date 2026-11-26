#pragma once

#include "jade/b2d/Body.hpp"
#include "jade/b2d/BodyDef.hpp"
#include "jade/b2d/Error.hpp"
#include "jade/b2d/Ids.hpp"
#include "jade/b2d/TaskSystem.hpp"
#include "jade/b2d/Vec2.hpp"
#include "jade/b2d/WorldDef.hpp"

#include <cstdint>
#include <memory>

namespace jade::b2d
{
    // Snapshot of simulation size
    struct WorldCounters
    {
        // Bodies in the world
        int bodyCount{ 0 };
        // Shapes in the world
        int shapeCount{ 0 };
        // Contacts currently alive
        int contactCount{ 0 };
        // Joints in the world
        int jointCount{ 0 };
        // Simulation islands, groups of touching bodies that sleep together
        int islandCount{ 0 };
        // Tasks enqueued during the last step
        int taskCount{ 0 };
    };

    class WorldRef
    {
    public:
        constexpr WorldRef() noexcept = default;

        constexpr explicit WorldRef(WorldId id) noexcept : m_Id{ id }
        {
        }

        [[nodiscard]] constexpr WorldId GetId() const noexcept
        {
            return m_Id;
        }

        [[nodiscard]] bool IsValid() const noexcept;

        void Step(float timeStep, int subStepCount = 4) const noexcept;

        [[nodiscard]] Vec2 GetGravity() const noexcept;
        void SetGravity(Vec2 gravity) const noexcept;

        [[nodiscard]] bool IsSleepingEnabled() const noexcept;
        void EnableSleeping(bool enable) const noexcept;
        [[nodiscard]] bool IsContinuousEnabled() const noexcept;
        void EnableContinuous(bool enable) const noexcept;

        [[nodiscard]] float GetRestitutionThreshold() const noexcept;
        void SetRestitutionThreshold(float value) const noexcept;
        [[nodiscard]] float GetHitEventThreshold() const noexcept;
        void SetHitEventThreshold(float value) const noexcept;
        [[nodiscard]] float GetMaxLinearSpeed() const noexcept;
        void SetMaxLinearSpeed(float value) const noexcept;

        [[nodiscard]] int GetAwakeBodyCount() const noexcept;
        [[nodiscard]] int GetWorkerCount() const noexcept;
        [[nodiscard]] WorldCounters GetCounters() const noexcept;
        [[nodiscard]] std::uint64_t GetStateHash() const noexcept;

        [[nodiscard]] void* GetRawUserData() const noexcept;
        void SetRawUserData(void* pUserData) const noexcept;

        template <typename T>
        [[nodiscard]] T* GetUserData() const noexcept
        {
            return static_cast<T*>(GetRawUserData());
        }

        template <typename T>
        void SetUserData(T* pUserData) const noexcept
        {
            SetRawUserData(static_cast<void*>(pUserData));
        }

        [[nodiscard]] Result<Body> CreateOwnedBody(const BodyDef& def) const;
        [[nodiscard]] Result<BodyRef> CreateBody(const BodyDef& def) const;

        [[nodiscard]] constexpr bool operator==(const WorldRef&) const noexcept = default;

    protected:
        WorldId m_Id{};
    };

    class World : public WorldRef
    {
    public:
        World() noexcept = default;
        World(const World&) = delete;
        World& operator=(const World&) = delete;
        World(World&& other) noexcept;
        World& operator=(World&& other) noexcept;
        ~World();

        [[nodiscard]] static Result<World> Create(const WorldDef& def = WorldDef{});

        [[nodiscard]] WorldRef Release() noexcept;
        void Destroy() noexcept;

        [[nodiscard]] const std::shared_ptr<TaskSystem>& GetTaskSystem() const noexcept
        {
            return m_pTaskSystem;
        }

    private:
        World(WorldId id, std::shared_ptr<TaskSystem> pTaskSystem) noexcept;

        std::shared_ptr<TaskSystem> m_pTaskSystem{};
    };
} // namespace jade::b2d
