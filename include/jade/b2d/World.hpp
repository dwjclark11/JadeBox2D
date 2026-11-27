#pragma once

#include "jade/b2d/Body.hpp"
#include "jade/b2d/BodyDef.hpp"
#include "jade/b2d/Callbacks.hpp"
#include "jade/b2d/Error.hpp"
#include "jade/b2d/Events.hpp"
#include "jade/b2d/Explosion.hpp"
#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Joint.hpp"
#include "jade/b2d/JointDef.hpp"
#include "jade/b2d/Mover.hpp"
#include "jade/b2d/Query.hpp"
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

        // Events are polled on the main thread after Step, see Events.hpp for lifetime
        [[nodiscard]] BodyEvents GetBodyEvents() const noexcept;
        [[nodiscard]] SensorEvents GetSensorEvents() const noexcept;
        [[nodiscard]] ContactEvents GetContactEvents() const noexcept;
        [[nodiscard]] JointEvents GetJointEvents() const noexcept;

        // Joints need two valid, different bodies of this world, creation must not run during Step
        [[nodiscard]] Result<DistanceJointRef> CreateJoint(const DistanceJointDef& def) const;
        [[nodiscard]] Result<FilterJointRef> CreateJoint(const FilterJointDef& def) const;
        [[nodiscard]] Result<MotorJointRef> CreateJoint(const MotorJointDef& def) const;
        [[nodiscard]] Result<MoverJointRef> CreateJoint(const MoverJointDef& def) const;
        [[nodiscard]] Result<PogoJointRef> CreateJoint(const PogoJointDef& def) const;
        [[nodiscard]] Result<PrismaticJointRef> CreateJoint(const PrismaticJointDef& def) const;
        [[nodiscard]] Result<RevoluteJointRef> CreateJoint(const RevoluteJointDef& def) const;
        [[nodiscard]] Result<WeldJointRef> CreateJoint(const WeldJointDef& def) const;
        [[nodiscard]] Result<WheelJointRef> CreateJoint(const WheelJointDef& def) const;

        [[nodiscard]] Result<DistanceJoint> CreateOwnedJoint(const DistanceJointDef& def) const;
        [[nodiscard]] Result<FilterJoint> CreateOwnedJoint(const FilterJointDef& def) const;
        [[nodiscard]] Result<MotorJoint> CreateOwnedJoint(const MotorJointDef& def) const;
        [[nodiscard]] Result<MoverJoint> CreateOwnedJoint(const MoverJointDef& def) const;
        [[nodiscard]] Result<PogoJoint> CreateOwnedJoint(const PogoJointDef& def) const;
        [[nodiscard]] Result<PrismaticJoint> CreateOwnedJoint(const PrismaticJointDef& def) const;
        [[nodiscard]] Result<RevoluteJoint> CreateOwnedJoint(const RevoluteJointDef& def) const;
        [[nodiscard]] Result<WeldJoint> CreateOwnedJoint(const WeldJointDef& def) const;
        [[nodiscard]] Result<WheelJoint> CreateOwnedJoint(const WheelJointDef& def) const;

        // Applies an impulse to nearby dynamic bodies, must not run during Step
        void Explode(const ExplosionDef& def) const noexcept;

        // Queries must not run during Step or inside a world callback
        // Shapes whose bounds overlap the box, so results are approximate
        TreeStats OverlapAABB(const AABB& aabb, const QueryFilter& filter, OverlapCallback callback) const noexcept;
        // Shapes that actually overlap the proxy
        TreeStats OverlapShape(const ShapeProxy& proxy, const QueryFilter& filter,
                               OverlapCallback callback) const noexcept;
        // Callback order is arbitrary, return fractions to find the closest or collect all
        TreeStats CastRay(Vec2 origin, Vec2 translation, const QueryFilter& filter,
                          CastCallback callback) const noexcept;
        [[nodiscard]] RayResult CastRayClosest(Vec2 origin, Vec2 translation, const QueryFilter& filter) const noexcept;
        TreeStats CastShape(const ShapeProxy& proxy, Vec2 translation, const QueryFilter& filter,
                            CastCallback callback) const noexcept;

        // Character mover queries use a world space capsule with a radius above twice the linear slop
        // Returns the fraction of the translation the mover can travel, 1 means no hit
        [[nodiscard]] float CastMover(const Capsule& mover, Vec2 translation, const QueryFilter& filter) const noexcept;
        // Gathers collision planes for SolvePlanes, planes are in world space
        void CollideMover(const Capsule& mover, const QueryFilter& filter, PlaneCallback callback) const noexcept;

        [[nodiscard]] constexpr bool operator==(const WorldRef&) const noexcept = default;

    protected:
        WorldId m_Id{};
    };

    namespace detail
    {
        struct WorldCallbacks;
    } // namespace detail

    class World : public WorldRef
    {
    public:
        World() noexcept;
        World(const World&) = delete;
        World& operator=(const World&) = delete;
        World(World&& other) noexcept;
        World& operator=(World&& other) noexcept;
        ~World();

        [[nodiscard]] static Result<World> Create(const WorldDef& def = WorldDef{});

        // Callbacks are stored by the owner and cleared by Release, an empty callback unregisters
        // Set them from the main thread, never during Step
        void SetCustomFilterCallback(CustomFilterCallback callback);
        void SetPreSolveCallback(PreSolveCallback callback);
        void SetPreContinuousCallback(PreContinuousCallback callback);

        // Gives up ownership and drops the callbacks, the caller must keep any TaskSystem alive
        [[nodiscard]] WorldRef Release() noexcept;
        void Destroy() noexcept;

        [[nodiscard]] const std::shared_ptr<TaskSystem>& GetTaskSystem() const noexcept
        {
            return m_pTaskSystem;
        }

    private:
        World(WorldId id, std::shared_ptr<TaskSystem> pTaskSystem) noexcept;

    private:
        std::shared_ptr<TaskSystem> m_pTaskSystem{};
        std::unique_ptr<detail::WorldCallbacks> m_pCallbacks{};
    };
} // namespace jade::b2d
