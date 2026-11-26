#include <jade/b2d/JadeBox2D.hpp>

#include <doctest/doctest.h>

#include <cstdint>
#include <memory>
#include <utility>

using namespace jade::b2d;

namespace
{
    class CountingTaskSystem final : public TaskSystem
    {
    public:
        explicit CountingTaskSystem(int workerCount) : m_workerCount{ workerCount }
        {
        }

        [[nodiscard]] int GetWorkerCount() const noexcept override
        {
            return m_workerCount;
        }

        void* Enqueue(TaskFn* pTask, void* pTaskContext) override
        {
            ++m_enqueueCount;
            pTask(pTaskContext);
            return nullptr;
        }

        void Finish(void*) override
        {
            ++m_finishCount;
        }

        int m_enqueueCount{ 0 };
        int m_finishCount{ 0 };

    private:
        int m_workerCount{ 1 };
    };

    std::uint64_t RunScene(const WorldDef& def)
    {
        auto world = World::Create(def);
        REQUIRE(world.has_value());

        auto ground = world->CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, -1.0f } });
        REQUIRE(ground.has_value());
        REQUIRE(ground->CreateShape(ShapeDef{}, Polygon::MakeBox(100.0f, 1.0f)).has_value());

        std::vector<Body> bodies;
        std::vector<Shape> shapes;
        std::uint32_t seed = 12345u;
        auto nextFloat = [&seed]()
        {
            seed = seed * 1664525u + 1013904223u;
            return static_cast<float>(seed >> 8) / static_cast<float>(1u << 24);
        };

        for (int i = 0; i < 160; ++i)
        {
            const float x = static_cast<float>(i % 16) * 1.2f - 9.0f + nextFloat() * 0.1f;
            const float y = 0.6f + static_cast<float>(i / 16) * 1.1f;

            auto body = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ x, y } });
            REQUIRE(body.has_value());

            if (i % 2 == 0)
            {
                auto shape = body->CreateOwnedShape(ShapeDef{}, Polygon::MakeBox(0.5f, 0.5f));
                REQUIRE(shape.has_value());
                shapes.push_back(std::move(*shape));
            }
            else
            {
                auto shape = body->CreateOwnedShape(ShapeDef{}, Circle{ Vec2{}, 0.5f });
                REQUIRE(shape.has_value());
                shapes.push_back(std::move(*shape));
            }

            bodies.push_back(std::move(*body));
        }

        for (int step = 0; step < 120; ++step)
        {
            world->Step(1.0f / 60.0f, 4);
        }

        return world->GetStateHash();
    }
} // namespace

TEST_CASE("Inline task system matches the default single threaded world")
{
    WorldDef baseline;
    const std::uint64_t reference = RunScene(baseline);

    WorldDef inlineDef;
    inlineDef.taskSystem = std::make_shared<InlineTaskSystem>();
    CHECK(RunScene(inlineDef) == reference);
}

TEST_CASE("Custom task system receives work and keeps the result identical")
{
    WorldDef baseline;
    const std::uint64_t reference = RunScene(baseline);

    auto system = std::make_shared<CountingTaskSystem>(4);
    WorldDef def;
    def.taskSystem = system;

    CHECK(RunScene(def) == reference);
    CHECK(system->m_enqueueCount > 0);
}

TEST_CASE("Worker count reflects the task system")
{
    WorldDef def;
    def.taskSystem = std::make_shared<CountingTaskSystem>(3);

    auto world = World::Create(def);
    REQUIRE(world.has_value());
    CHECK(world->GetWorkerCount() == 3);
    CHECK(world->GetTaskSystem().get() != nullptr);
}

TEST_CASE("Built in scheduler gives the same result as single threaded")
{
    WorldDef baseline;
    const std::uint64_t reference = RunScene(baseline);

    for (const int workers : { 2, 4 })
    {
        WorldDef def;
        def.workerCount = workers;
        CHECK(RunScene(def) == reference);
    }
}

TEST_CASE("Task system outlives world moves")
{
    auto system = std::make_shared<CountingTaskSystem>(2);
    WorldDef def;
    def.taskSystem = system;

    auto created = World::Create(def);
    REQUIRE(created.has_value());

    World moved = std::move(*created);
    CHECK(system.use_count() == 3);

    moved.Destroy();
    CHECK(system.use_count() >= 2);
}
