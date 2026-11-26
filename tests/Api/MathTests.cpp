#include <jade/b2d/JadeBox2D.hpp>

#include <doctest/doctest.h>

#include <cmath>


using namespace jade::b2d;

static_assert(Dot(Vec2{ 1.0f, 2.0f }, Vec2{ 3.0f, 4.0f }) == 11.0f);
static_assert(Cross(Vec2{ 1.0f, 0.0f }, Vec2{ 0.0f, 1.0f }) == 1.0f);
static_assert((Vec2{ 1.0f, 2.0f } + Vec2{ 3.0f, 4.0f }) == Vec2{ 4.0f, 6.0f });
static_assert((2.0f * Vec2{ 1.0f, 2.0f }) == Vec2{ 2.0f, 4.0f });
static_assert(LeftPerp(Vec2{ 1.0f, 0.0f }) == Vec2{ 0.0f, 1.0f });
static_assert(Rot::Identity().Rotate(Vec2{ 3.0f, 4.0f }) == Vec2{ 3.0f, 4.0f });
static_assert(Transform::Identity().TransformPoint(Vec2{ 3.0f, 4.0f }) == Vec2{ 3.0f, 4.0f });

TEST_CASE("Vec2 length and normalize")
{
    CHECK(Length(Vec2{ 3.0f, 4.0f }) == doctest::Approx(5.0f));
    CHECK(Distance(Vec2{ 1.0f, 1.0f }, Vec2{ 4.0f, 5.0f }) == doctest::Approx(5.0f));

    const Vec2 n = Normalize(Vec2{ 0.0f, 10.0f });
    CHECK(n.x == doctest::Approx(0.0f));
    CHECK(n.y == doctest::Approx(1.0f));
    CHECK(Normalize(Vec2{}) == Vec2{});
}

TEST_CASE("Rot angle round trip")
{
    for (const float angle : { -3.0f, -1.5f, -0.25f, 0.0f, 0.5f, 1.0f, 2.5f })
    {
        const Rot q = Rot::FromAngle(angle);
        CHECK(q.c * q.c + q.s * q.s == doctest::Approx(1.0f).epsilon(1e-4));
        CHECK(q.GetAngle() == doctest::Approx(angle).epsilon(2e-3));
    }
}

TEST_CASE("Rot rotate and inverse rotate")
{
    const Rot q = Rot::FromAngle(1.2f);
    const Vec2 v{ 2.0f, -1.0f };
    const Vec2 back = q.InverseRotate(q.Rotate(v));
    CHECK(back.x == doctest::Approx(v.x));
    CHECK(back.y == doctest::Approx(v.y));
}

TEST_CASE("Rot multiply")
{
    const Rot a = Rot::FromAngle(0.4f);
    const Rot b = Rot::FromAngle(0.7f);
    const Rot ab = a * b;
    const Rot expected = Rot::FromAngle(1.1f);
    CHECK(ab.c == doctest::Approx(expected.c).epsilon(1e-2));
    CHECK(ab.s == doctest::Approx(expected.s).epsilon(1e-2));

    const Rot back = InverseMultiply(a, ab);
    CHECK(back.c == doctest::Approx(b.c).epsilon(1e-4));
    CHECK(back.s == doctest::Approx(b.s).epsilon(1e-4));
}

TEST_CASE("Transform round trip")
{
    const Transform t{ Vec2{ 5.0f, -2.0f }, Rot::FromAngle(0.8f) };
    const Vec2 p{ 1.5f, 3.5f };
    const Vec2 back = t.InverseTransformPoint(t.TransformPoint(p));
    CHECK(back.x == doctest::Approx(p.x).epsilon(1e-4));
    CHECK(back.y == doctest::Approx(p.y).epsilon(1e-4));
}

TEST_CASE("AABB queries")
{
    const AABB a{ Vec2{ 0.0f, 0.0f }, Vec2{ 2.0f, 2.0f } };
    const AABB b{ Vec2{ 1.0f, 1.0f }, Vec2{ 3.0f, 3.0f } };
    const AABB c{ Vec2{ 5.0f, 5.0f }, Vec2{ 6.0f, 6.0f } };

    CHECK(a.Overlaps(b));
    CHECK_FALSE(a.Overlaps(c));
    CHECK(a.Contains(Vec2{ 1.0f, 1.0f }));
    CHECK_FALSE(a.Contains(b));
    CHECK(a.Union(c).Contains(a));
    CHECK(a.Union(c).Contains(c));
    CHECK(a.GetCenter() == Vec2{ 1.0f, 1.0f });
    CHECK(a.GetExtents() == Vec2{ 1.0f, 1.0f });
}

TEST_CASE("Polygon makers")
{
    const Polygon box = Polygon::MakeBox(1.0f, 2.0f);
    CHECK(box.GetCount() == 4);
    CHECK(box.GetVertices().size() == 4);
    CHECK(box.GetRadius() == 0.0f);
    CHECK(box.GetCentroid() == Vec2{});

    const Polygon rounded = Polygon::MakeRoundedBox(1.0f, 1.0f, 0.1f);
    CHECK(rounded.GetRadius() == doctest::Approx(0.1f));

    const Polygon offset = Polygon::MakeOffsetBox(0.5f, 0.5f, Vec2{ 3.0f, 0.0f });
    CHECK(offset.GetCentroid().x == doctest::Approx(3.0f));
}

TEST_CASE("Polygon from points")
{
    const std::array<Vec2, 3> triangle{ Vec2{ 0.0f, 0.0f }, Vec2{ 1.0f, 0.0f }, Vec2{ 0.0f, 1.0f } };
    const auto poly = Polygon::FromPoints(triangle);
    REQUIRE(poly.has_value());
    CHECK(poly->GetCount() == 3);

    const std::array<Vec2, 3> line{ Vec2{ 0.0f, 0.0f }, Vec2{ 1.0f, 0.0f }, Vec2{ 2.0f, 0.0f } };
    CHECK_FALSE(Polygon::FromPoints(line).has_value());

    const std::array<Vec2, 2> tooFew{ Vec2{ 0.0f, 0.0f }, Vec2{ 1.0f, 0.0f } };
    CHECK_FALSE(Polygon::FromPoints(tooFew).has_value());

    std::array<Vec2, 9> tooMany{};
    for (std::size_t i = 0; i < tooMany.size(); ++i)
    {
        const float a = static_cast<float>(i) * 0.6981317f;
        tooMany[i] = Vec2{ std::cos(a), std::sin(a) };
    }
    CHECK_FALSE(Polygon::FromPoints(tooMany).has_value());

    const std::array<Vec2, 3> nan{ Vec2{ 0.0f, 0.0f }, Vec2{ NAN, 0.0f }, Vec2{ 0.0f, 1.0f } };
    CHECK_FALSE(Polygon::FromPoints(nan).has_value());
}
