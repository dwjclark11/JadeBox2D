#include <jade/b2d/JadeBox2D.hpp>

#include <doctest/doctest.h>

#include <type_traits>
#include <unordered_set>

using namespace jade::b2d;

static_assert(!std::is_convertible_v<BodyId, ShapeId>);
static_assert(!std::is_convertible_v<ShapeId, BodyId>);
static_assert(!std::is_convertible_v<BodyId, bool>);
static_assert(std::is_trivially_copyable_v<BodyId>);
static_assert(std::is_trivially_copyable_v<WorldId>);
static_assert(std::is_trivially_copyable_v<Polygon>);
static_assert(std::is_nothrow_move_constructible_v<Body>);
static_assert(std::is_nothrow_move_constructible_v<Shape>);
static_assert(std::is_nothrow_move_constructible_v<World>);
static_assert(!std::is_copy_constructible_v<Body>);
static_assert(!std::is_copy_constructible_v<Shape>);
static_assert(!std::is_copy_constructible_v<World>);
static_assert(std::is_copy_constructible_v<BodyRef>);
static_assert(std::is_copy_constructible_v<ShapeRef>);
static_assert(std::is_copy_constructible_v<WorldRef>);

TEST_CASE("Default ids are null")
{
    CHECK(WorldId{}.IsNull());
    CHECK(BodyId{}.IsNull());
    CHECK(ShapeId{}.IsNull());
    CHECK(ChainId{}.IsNull());
    CHECK(JointId{}.IsNull());
    CHECK(ContactId{}.IsNull());
    CHECK_FALSE(static_cast<bool>(BodyId{}));
}

TEST_CASE("Id store and load")
{
    const BodyId id = BodyId::FromU64(0x0000000500030007ull);
    CHECK(id.ToU64() == 0x0000000500030007ull);
    CHECK_FALSE(id.IsNull());
    CHECK(id == BodyId::FromU64(0x0000000500030007ull));
    CHECK(id != BodyId{});

    const WorldId world = WorldId::FromU32(0x00020009u);
    CHECK(world.ToU32() == 0x00020009u);
    CHECK_FALSE(world.IsNull());
}

TEST_CASE("Ids are hashable")
{
    std::unordered_set<BodyId> bodies;
    bodies.insert(BodyId::FromU64(1ull << 32));
    bodies.insert(BodyId::FromU64(2ull << 32));
    bodies.insert(BodyId::FromU64(1ull << 32));
    CHECK(bodies.size() == 2);

    std::unordered_set<WorldId> worlds;
    worlds.insert(WorldId::FromU32(1u << 16));
    CHECK(worlds.size() == 1);
}
