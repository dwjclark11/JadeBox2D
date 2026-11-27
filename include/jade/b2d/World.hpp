#pragma once

#include "jade/b2d/AABB.hpp"
#include "jade/b2d/Body.hpp"
#include "jade/b2d/BodyDef.hpp"
#include "jade/b2d/Callbacks.hpp"
#include "jade/b2d/DebugDraw.hpp"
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

    // Contact solver softness, applied to all contacts
    struct ContactTuning
    {
        // Stiffness in cycles per second
        float hertz{ 30.0f };
        float dampingRatio{ 10.0f };
        // Cap on overlap recovery speed (m/s)
        float pushSpeed{ 3.0f };

        [[nodiscard]] constexpr bool operator==(const ContactTuning&) const noexcept = default;
    };

    // Times of the last step in milliseconds
    struct Profile
    {
        float step{ 0.0f };
        float pairs{ 0.0f };
        float collide{ 0.0f };
        float solve{ 0.0f };
        float solverSetup{ 0.0f };
        float constraints{ 0.0f };
        float prepareConstraints{ 0.0f };
        float integrateVelocities{ 0.0f };
        float warmStart{ 0.0f };
        float solveImpulses{ 0.0f };
        float integratePositions{ 0.0f };
        float relaxImpulses{ 0.0f };
        float restitution{ 0.0f };
        float storeImpulses{ 0.0f };
        float splitIslands{ 0.0f };
        float transforms{ 0.0f };
        float sensorHits{ 0.0f };
        float jointEvents{ 0.0f };
        float hitEvents{ 0.0f };
        float refit{ 0.0f };
        float bullets{ 0.0f };
        float sleepIslands{ 0.0f };
        float sensors{ 0.0f };

        [[nodiscard]] constexpr bool operator==(const Profile&) const noexcept = default;
    };

    // Mixes the friction or restitution of two touching shapes, return the mixed value
    // Called from worker threads during Step with no context, so it must be thread safe, must not throw
    // and must not touch the world or other mutable state
    using MixingCallback = float(float valueA, std::uint64_t userMaterialIdA, float valueB,
                                 std::uint64_t userMaterialIdB) noexcept;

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
        // Clamped to [1, 32], with a custom TaskSystem keep it at or below the threads you can run
        void SetWorkerCount(int count) const noexcept;

        // Tuning setters ignore negative or invalid values and do nothing during Step
        [[nodiscard]] ContactTuning GetContactTuning() const noexcept;
        void SetContactTuning(const ContactTuning& tuning) const noexcept;
        [[nodiscard]] float GetContactRecycleDistance() const noexcept;
        void SetContactRecycleDistance(float distance) const noexcept;
        [[nodiscard]] int GetRestitutionIterations() const noexcept;
        void SetRestitutionIterations(int iterations) const noexcept;
        [[nodiscard]] bool IsRestitutionPropagationEnabled() const noexcept;
        void EnableRestitutionPropagation(bool enable) const noexcept;
        [[nodiscard]] bool IsWarmStartingEnabled() const noexcept;
        void EnableWarmStarting(bool enable) const noexcept;
        // Testing aid, forces the SSE2 contact solver even when AVX2 is available
        void EnableSse2Fallback(bool enable) const noexcept;

        // Null restores the Box2D default mixing, set from the main thread and never during Step
        void SetFrictionCallback(MixingCallback* pCallback) const noexcept;
        void SetRestitutionCallback(MixingCallback* pCallback) const noexcept;

        // Union of all shape bounds
        [[nodiscard]] AABB GetBounds() const noexcept;
        [[nodiscard]] Profile GetProfile() const noexcept;
        // Largest sizes seen so far, feed it back into WorldDef::capacity to avoid allocations
        [[nodiscard]] Capacity GetMaxCapacity() const noexcept;
        // For testing and benchmarks
        void RebuildStaticTree() const noexcept;
        // Writes box2d_memory.txt into the current directory
        void DumpMemoryStats() const noexcept;

        // Draws through the callbacks, must not run during Step
        void Draw(DebugDraw& draw, const DebugDrawOptions& options = {}) const noexcept;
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
