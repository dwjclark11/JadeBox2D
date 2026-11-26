#include <jade/b2d/JadeBox2D.hpp>

#include <doctest/doctest.h>

#include "Convert.hpp"

#include <cstring>

using namespace jade::b2d;

TEST_CASE("WorldDef defaults match Box2D")
{
    CHECK(WorldDef{} == WorldDef::Default());

    const b2WorldDef raw = b2DefaultWorldDef();
    const WorldDef def{};
    CHECK(def.gravity == detail::FromC(raw.gravity));
    CHECK(def.restitutionThreshold == raw.restitutionThreshold);
    CHECK(def.restitutionIterations == raw.restitutionIterations);
    CHECK(def.enableRestitutionPropagation == raw.enableRestitutionPropagation);
    CHECK(def.hitEventThreshold == raw.hitEventThreshold);
    CHECK(def.contactHertz == raw.contactHertz);
    CHECK(def.contactDampingRatio == raw.contactDampingRatio);
    CHECK(def.contactSpeed == raw.contactSpeed);
    CHECK(def.maximumLinearSpeed == raw.maximumLinearSpeed);
    CHECK(def.enableSleep == raw.enableSleep);
    CHECK(def.enableContinuous == raw.enableContinuous);
    CHECK(def.userData == raw.userData);
    CHECK(def.capacity == detail::FromC(raw.capacity));
}

TEST_CASE("BodyDef defaults match Box2D")
{
    CHECK(BodyDef{} == BodyDef::Default());

    const b2BodyDef raw = b2DefaultBodyDef();
    const b2BodyDef converted = detail::ToC(BodyDef{});
    CHECK(detail::FromC(raw) == BodyDef{});
    CHECK(detail::FromC(converted) == detail::FromC(raw));
    CHECK(converted.internalValue == raw.internalValue);
}

TEST_CASE("ShapeDef defaults match Box2D")
{
    CHECK(ShapeDef{} == ShapeDef::Default());

    const b2ShapeDef raw = b2DefaultShapeDef();
    const b2ShapeDef converted = detail::ToC(ShapeDef{});
    CHECK(detail::FromC(raw) == ShapeDef{});
    CHECK(detail::FromC(converted) == detail::FromC(raw));
    CHECK(converted.internalValue == raw.internalValue);
}

TEST_CASE("Filter and material defaults match Box2D")
{
    const b2Filter filter = b2DefaultFilter();
    CHECK(Filter{}.categoryBits == filter.categoryBits);
    CHECK(Filter{}.maskBits == filter.maskBits);
    CHECK(Filter{}.groupIndex == filter.groupIndex);

    const b2QueryFilter query = b2DefaultQueryFilter();
    CHECK(QueryFilter{}.categoryBits == query.categoryBits);
    CHECK(QueryFilter{}.maskBits == query.maskBits);

    const b2SurfaceMaterial material = b2DefaultSurfaceMaterial();
    CHECK(SurfaceMaterial{} == detail::FromC(material));
}

TEST_CASE("Polygon makers match Box2D")
{
    const auto same = [](const Polygon& a, const b2Polygon& b)
    {
        const b2Polygon converted = detail::ToC(a);
        return std::memcmp(&converted, &b, sizeof(b2Polygon)) == 0;
    };

    CHECK(same(Polygon::MakeBox(1.0f, 2.0f), b2MakeBox(1.0f, 2.0f)));
    CHECK(same(Polygon::MakeSquare(1.5f), b2MakeSquare(1.5f)));
    CHECK(same(Polygon::MakeRoundedBox(1.0f, 2.0f, 0.2f), b2MakeRoundedBox(1.0f, 2.0f, 0.2f)));

    const Rot rot = Rot::FromAngle(0.3f);
    CHECK(same(Polygon::MakeOffsetBox(1.0f, 2.0f, Vec2{ 3.0f, 4.0f }, rot),
               b2MakeOffsetBox(1.0f, 2.0f, b2Vec2{ 3.0f, 4.0f }, b2MakeRot(0.3f))));
}

TEST_CASE("Polygon from points matches Box2D hull path")
{
    const std::array<Vec2, 5> points{ Vec2{ 0.0f, 0.0f }, Vec2{ 2.0f, 0.0f }, Vec2{ 3.0f, 1.0f }, Vec2{ 1.0f, 2.5f },
                                      Vec2{ -1.0f, 1.0f } };

    const auto poly = Polygon::FromPoints(points, 0.05f);
    REQUIRE(poly.has_value());

    const b2Hull hull = b2ComputeHull(reinterpret_cast<const b2Vec2*>(points.data()), 5);
    const b2Polygon expected = b2MakePolygon(&hull, 0.05f);
    const b2Polygon actual = detail::ToC(*poly);
    CHECK(std::memcmp(&expected, &actual, sizeof(b2Polygon)) == 0);
}

TEST_CASE("Id conversions are lossless")
{
    const b2BodyId raw{ 7, 2, 5 };
    const BodyId id = detail::FromC(raw);
    CHECK(id.ToU64() == b2StoreBodyId(raw));

    const b2WorldId rawWorld{ 3, 9 };
    const WorldId world = detail::FromC(rawWorld);
    CHECK(world.ToU32() == b2StoreWorldId(rawWorld));

    const b2ShapeId rawShape{ 11, 1, 4 };
    CHECK(detail::FromC(rawShape).ToU64() == b2StoreShapeId(rawShape));
}
