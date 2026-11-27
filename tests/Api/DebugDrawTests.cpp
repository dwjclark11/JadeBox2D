#include <jade/b2d/JadeBox2D.hpp>

#include "../TestScene.hpp"

#include <doctest/doctest.h>

#include <string>
#include <utility>
#include <vector>

using namespace jade::b2d;

namespace
{
    struct CountingDraw final : DebugDraw
    {
        int polygons{ 0 };
        int solidPolygons{ 0 };
        int circles{ 0 };
        int solidCircles{ 0 };
        int capsules{ 0 };
        int lines{ 0 };
        int transforms{ 0 };
        int points{ 0 };
        int strings{ 0 };
        int bounds{ 0 };
        std::vector<std::string> text{};
        std::size_t lastVertexCount{ 0 };

        void DrawPolygon(const Transform&, std::span<const Vec2>, HexColor) override
        {
            ++polygons;
        }

        void DrawSolidPolygon(const Transform&, std::span<const Vec2> vertices, float, HexColor) override
        {
            ++solidPolygons;
            lastVertexCount = vertices.size();
        }

        void DrawCircle(Vec2, float, HexColor) override
        {
            ++circles;
        }

        void DrawSolidCircle(const Transform&, Vec2, float, HexColor) override
        {
            ++solidCircles;
        }

        void DrawSolidCapsule(Vec2, Vec2, float, HexColor) override
        {
            ++capsules;
        }

        void DrawLine(Vec2, Vec2, HexColor) override
        {
            ++lines;
        }

        void DrawTransform(const Transform&) override
        {
            ++transforms;
        }

        void DrawPoint(Vec2, float, HexColor) override
        {
            ++points;
        }

        void DrawString(Vec2, const char* pText, HexColor) override
        {
            ++strings;
            text.emplace_back(pText);
        }

        void DrawBounds(const AABB&, HexColor) override
        {
            ++bounds;
        }

        [[nodiscard]] int Total() const
        {
            return polygons + solidPolygons + circles + solidCircles + capsules + lines + transforms + points +
                   strings + bounds;
        }
    };

    struct DrawScene
    {
        World world;
        Body ground;
        Body ball;
        Body capsule;
        RevoluteJoint joint;
    };

    DrawScene MakeDrawScene()
    {
        DrawScene scene;
        auto world = World::Create();
        REQUIRE(world.has_value());
        scene.world = std::move(*world);

        auto ground = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Static, .name = "ground" });
        REQUIRE(ground.has_value());
        scene.ground = std::move(*ground);
        REQUIRE(
            scene.ground.CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(10.0f, 1.0f, Vec2{ 0.0f, -1.0f })).has_value());

        auto ball = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, 3.0f } });
        REQUIRE(ball.has_value());
        scene.ball = std::move(*ball);
        REQUIRE(scene.ball.CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.5f }).has_value());

        auto capsule =
            scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 3.0f, 3.0f } });
        REQUIRE(capsule.has_value());
        scene.capsule = std::move(*capsule);
        REQUIRE(scene.capsule.CreateShape(ShapeDef{}, Capsule{ Vec2{ -0.5f, 0.0f }, Vec2{ 0.5f, 0.0f }, 0.25f })
                    .has_value());

        auto joint = scene.world.CreateOwnedJoint(
            RevoluteJointDef{ .base = { .bodyA = scene.ground.GetId(), .bodyB = scene.capsule.GetId() } });
        REQUIRE(joint.has_value());
        scene.joint = std::move(*joint);
        return scene;
    }
} // namespace

TEST_CASE("Default options draw shapes only")
{
    DrawScene scene = MakeDrawScene();
    CountingDraw draw;
    scene.world.Draw(draw);

    CHECK(draw.solidPolygons == 1);
    CHECK(draw.lastVertexCount == 4);
    CHECK(draw.solidCircles == 1);
    CHECK(draw.capsules == 1);
    CHECK(draw.lines == 0);
    CHECK(draw.points == 0);
    CHECK(draw.strings == 0);
    CHECK(draw.bounds == 0);
    CHECK(draw.Total() == 3);
}

TEST_CASE("Optional layers draw extra primitives")
{
    DrawScene scene = MakeDrawScene();
    scene.world.Step(test::TimeStep);

    {
        CountingDraw draw;
        scene.world.Draw(draw, DebugDrawOptions{ .drawShapes = false, .drawBounds = true });
        CHECK(draw.bounds == 3);
        CHECK(draw.solidPolygons == 0);
    }

    {
        CountingDraw draw;
        scene.world.Draw(draw, DebugDrawOptions{ .drawShapes = false, .drawJoints = true });
        CHECK(draw.lines + draw.points + draw.transforms > 0);
        CHECK(draw.solidCircles == 0);
    }

    {
        CountingDraw draw;
        scene.world.Draw(draw, DebugDrawOptions{ .drawShapes = false, .drawBodyNames = true });
        REQUIRE(draw.text.size() == 1);
        CHECK(draw.text[0] == "ground");
    }

    {
        CountingDraw draw;
        scene.world.Draw(draw, DebugDrawOptions{ .drawShapes = false, .drawMass = true });
        CHECK(draw.transforms > 0);
    }
}

TEST_CASE("Contacts are drawn once bodies touch")
{
    DrawScene scene = MakeDrawScene();
    for (int i = 0; i < 120; ++i)
    {
        scene.world.Step(test::TimeStep);
    }

    CountingDraw draw;
    scene.world.Draw(draw, DebugDrawOptions{ .drawShapes = false, .drawContacts = true, .drawContactNormals = true });
    CHECK(draw.points > 0);
    CHECK(draw.lines > 0);
}

TEST_CASE("Drawing bounds limit what is drawn")
{
    DrawScene scene = MakeDrawScene();

    CountingDraw nothing;
    scene.world.Draw(nothing,
                     DebugDrawOptions{ .drawingBounds = AABB{ Vec2{ 100.0f, 100.0f }, Vec2{ 101.0f, 101.0f } } });
    CHECK(nothing.Total() == 0);

    CountingDraw onlyBall;
    scene.world.Draw(onlyBall, DebugDrawOptions{ .drawingBounds = AABB{ Vec2{ -1.0f, 2.0f }, Vec2{ 1.0f, 4.0f } } });
    CHECK(onlyBall.solidCircles == 1);
    CHECK(onlyBall.solidPolygons == 0);
    CHECK(onlyBall.capsules == 0);

    CountingDraw invalid;
    scene.world.Draw(invalid, DebugDrawOptions{ .drawingBounds = AABB{ Vec2{ 1.0f, 1.0f }, Vec2{ -1.0f, -1.0f } } });
    CHECK(invalid.Total() == 0);
}

TEST_CASE("Base class draws nothing and does not crash")
{
    DrawScene scene = MakeDrawScene();
    DebugDraw draw;
    scene.world.Draw(draw, DebugDrawOptions{ .drawJoints = true, .drawBounds = true, .drawMass = true });
}

TEST_CASE("Graph colors and rgb conversion")
{
    CHECK(GraphColorCount == 24);
    CHECK(GetGraphColor(-5) == GetGraphColor(0));
    CHECK(GetGraphColor(1000) == GetGraphColor(GraphColorCount - 1));
    CHECK(GetGraphColor(0) <= 0xFFFFFFu);

    const ColorRgb white = ToRgb(0xFFFFFF);
    CHECK(white.r == 1.0f);
    CHECK(white.g == 1.0f);
    CHECK(white.b == 1.0f);
    const ColorRgb red = ToRgb(0xFF0000);
    CHECK(red.r == 1.0f);
    CHECK(red.g == 0.0f);
    CHECK(red.b == 0.0f);
}
