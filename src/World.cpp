#include "jade/b2d/World.hpp"

#include "Convert.hpp"

#include <utility>

namespace jade::b2d
{
    namespace
    {
        void* EnqueueTrampoline(b2TaskCallbackFcn* pTask, void* pTaskContext, void* pUserContext)
        {
            auto* pSystem = static_cast<TaskSystem*>(pUserContext);
            return pSystem->Enqueue(reinterpret_cast<TaskSystem::TaskFn*>(pTask), pTaskContext);
        }

        void FinishTrampoline(void* pUserTask, void* pUserContext)
        {
            auto* pSystem = static_cast<TaskSystem*>(pUserContext);
            pSystem->Finish(pUserTask);
        }
    } // namespace

    bool WorldRef::IsValid() const noexcept
    {
        return b2World_IsValid(detail::ToC(m_Id));
    }

    void WorldRef::Step(float timeStep, int subStepCount) const noexcept
    {
        b2World_Step(detail::ToC(m_Id), timeStep, subStepCount);
    }

    Vec2 WorldRef::GetGravity() const noexcept
    {
        return detail::FromC(b2World_GetGravity(detail::ToC(m_Id)));
    }

    void WorldRef::SetGravity(Vec2 gravity) const noexcept
    {
        b2World_SetGravity(detail::ToC(m_Id), detail::ToC(gravity));
    }

    bool WorldRef::IsSleepingEnabled() const noexcept
    {
        return b2World_IsSleepingEnabled(detail::ToC(m_Id));
    }

    void WorldRef::EnableSleeping(bool enable) const noexcept
    {
        b2World_EnableSleeping(detail::ToC(m_Id), enable);
    }

    bool WorldRef::IsContinuousEnabled() const noexcept
    {
        return b2World_IsContinuousEnabled(detail::ToC(m_Id));
    }

    void WorldRef::EnableContinuous(bool enable) const noexcept
    {
        b2World_EnableContinuous(detail::ToC(m_Id), enable);
    }

    float WorldRef::GetRestitutionThreshold() const noexcept
    {
        return b2World_GetRestitutionThreshold(detail::ToC(m_Id));
    }

    void WorldRef::SetRestitutionThreshold(float value) const noexcept
    {
        b2World_SetRestitutionThreshold(detail::ToC(m_Id), value);
    }

    float WorldRef::GetHitEventThreshold() const noexcept
    {
        return b2World_GetHitEventThreshold(detail::ToC(m_Id));
    }

    void WorldRef::SetHitEventThreshold(float value) const noexcept
    {
        b2World_SetHitEventThreshold(detail::ToC(m_Id), value);
    }

    float WorldRef::GetMaxLinearSpeed() const noexcept
    {
        return b2World_GetMaxLinearSpeed(detail::ToC(m_Id));
    }

    void WorldRef::SetMaxLinearSpeed(float value) const noexcept
    {
        b2World_SetMaxLinearSpeed(detail::ToC(m_Id), value);
    }

    int WorldRef::GetAwakeBodyCount() const noexcept
    {
        return b2World_GetAwakeBodyCount(detail::ToC(m_Id));
    }

    int WorldRef::GetWorkerCount() const noexcept
    {
        return b2World_GetWorkerCount(detail::ToC(m_Id));
    }

    WorldCounters WorldRef::GetCounters() const noexcept
    {
        const b2Counters c = b2World_GetCounters(detail::ToC(m_Id));
        return { c.bodyCount, c.shapeCount, c.contactCount, c.jointCount, c.islandCount, c.taskCount };
    }

    std::uint64_t WorldRef::GetStateHash() const noexcept
    {
        return b2World_GetStateHash(detail::ToC(m_Id));
    }

    void* WorldRef::GetRawUserData() const noexcept
    {
        return b2World_GetUserData(detail::ToC(m_Id));
    }

    void WorldRef::SetRawUserData(void* pUserData) const noexcept
    {
        b2World_SetUserData(detail::ToC(m_Id), pUserData);
    }

    Result<Body> WorldRef::CreateOwnedBody(const BodyDef& def) const
    {
        return Body::Create(m_Id, def);
    }

    Result<BodyRef> WorldRef::CreateBody(const BodyDef& def) const
    {
        Result<Body> body = Body::Create(m_Id, def);
        if (!body)
        {
            return std::unexpected{ body.error() };
        }

        return body->Release();
    }

    World::World(WorldId id, std::shared_ptr<TaskSystem> pTaskSystem) noexcept : m_pTaskSystem{ std::move(pTaskSystem) }
    {
        m_Id = id;
    }

    World::World(World&& other) noexcept : m_pTaskSystem{ std::move(other.m_pTaskSystem) }
    {
        m_Id = std::exchange(other.m_Id, WorldId{});
    }

    World& World::operator=(World&& other) noexcept
    {
        if (this != &other)
        {
            Destroy();
            m_Id = std::exchange(other.m_Id, WorldId{});
            m_pTaskSystem = std::move(other.m_pTaskSystem);
        }

        return *this;
    }

    World::~World()
    {
        Destroy();
    }

    Result<World> World::Create(const WorldDef& def)
    {
        if (!detail::IsValid(def))
        {
            return std::unexpected{ Error::InvalidDefinition };
        }

        b2WorldDef cDef = b2DefaultWorldDef();
        cDef.gravity = detail::ToC(def.gravity);
        cDef.restitutionThreshold = def.restitutionThreshold;
        cDef.restitutionIterations = def.restitutionIterations;
        cDef.enableRestitutionPropagation = def.enableRestitutionPropagation;
        cDef.hitEventThreshold = def.hitEventThreshold;
        cDef.contactHertz = def.contactHertz;
        cDef.contactDampingRatio = def.contactDampingRatio;
        cDef.contactSpeed = def.contactSpeed;
        cDef.maximumLinearSpeed = def.maximumLinearSpeed;
        cDef.enableSleep = def.enableSleep;
        cDef.enableContinuous = def.enableContinuous;
        cDef.workerCount = def.workerCount;
        cDef.userData = def.userData;
        cDef.capacity = detail::ToC(def.capacity);

        if (def.taskSystem)
        {
            cDef.workerCount = def.taskSystem->GetWorkerCount();
            cDef.enqueueTask = &EnqueueTrampoline;
            cDef.finishTask = &FinishTrampoline;
            cDef.userTaskContext = def.taskSystem.get();
        }

        const b2WorldId id = b2CreateWorld(&cDef);
        if (B2_IS_NULL(id))
        {
            return std::unexpected{ Error::CreationFailed };
        }

        return World{ detail::FromC(id), def.taskSystem };
    }

    WorldRef World::Release() noexcept
    {
        return WorldRef{ std::exchange(m_Id, WorldId{}) };
    }

    void World::Destroy() noexcept
    {
        if (b2World_IsValid(detail::ToC(m_Id)))
        {
            b2DestroyWorld(detail::ToC(m_Id));
        }

        m_Id = WorldId{};
    }
} // namespace jade::b2d
