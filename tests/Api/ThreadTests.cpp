#include "../TestScene.hpp"

#include <thread>
#include <vector>

using namespace jade::b2d;
using namespace jade::b2d::test;

namespace
{
    constexpr int BodyCount{ 80 };
    constexpr int StepCount{ 90 };
    constexpr int ThreadCount{ 8 };

    // Doctest macros are not thread safe, so threads only store results
    std::vector<std::optional<std::uint64_t>> RunOnThreads(const WorldDef& def, int rounds)
    {
        std::vector<std::optional<std::uint64_t>> hashes(static_cast<std::size_t>(ThreadCount * rounds));

        for (int round = 0; round < rounds; ++round)
        {
            std::vector<std::jthread> threads;
            for (int t = 0; t < ThreadCount; ++t)
            {
                const std::size_t slot = static_cast<std::size_t>(round * ThreadCount + t);
                threads.emplace_back([&hashes, &def, slot] { hashes[slot] = RunPileScene(def, BodyCount, StepCount); });
            }
        }

        return hashes;
    }
} // namespace

TEST_CASE("Many single threaded worlds on threads match the main thread")
{
    const WorldDef def;
    const auto reference = RunPileScene(def, BodyCount, StepCount);
    REQUIRE(reference.has_value());

    for (const auto& hash : RunOnThreads(def, 3))
    {
        CHECK(hash == reference);
    }
}

TEST_CASE("Many worlds with their own workers on threads match the main thread")
{
    WorldDef def;
    def.workerCount = 2;
    const auto reference = RunPileScene(def, BodyCount, StepCount);
    REQUIRE(reference.has_value());

    for (const auto& hash : RunOnThreads(def, 2))
    {
        CHECK(hash == reference);
    }
}

TEST_CASE("Worker count does not change the result")
{
    WorldDef single;
    const auto reference = RunPileScene(single, BodyCount, StepCount);
    REQUIRE(reference.has_value());

    for (const int workers : { 2, 3, 4, 8 })
    {
        WorldDef def;
        def.workerCount = workers;
        CHECK(RunPileScene(def, BodyCount, StepCount) == reference);
    }
}
