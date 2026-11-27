#include <jade/b2d/JadeBox2D.hpp>

#include <cstdio>
#include <utility>

using namespace jade::b2d;

namespace
{
    // Override only what you render, a real backend would forward these to its renderer
    class CountingDraw final : public DebugDraw
    {
    public:
        void DrawSolidPolygon(const Transform&, std::span<const Vec2>, float, HexColor) override
        {
            ++m_Polygons;
        }

        void DrawSolidCircle(const Transform&, Vec2, float, HexColor) override
        {
            ++m_Circles;
        }

        void DrawSolidCapsule(Vec2, Vec2, float, HexColor) override
        {
            ++m_Capsules;
        }

        void DrawLine(Vec2, Vec2, HexColor) override
        {
            ++m_Lines;
        }

        void Print() const
        {
            std::printf("polygons %d  circles %d  capsules %d  lines %d\n", m_Polygons, m_Circles, m_Capsules, m_Lines);
        }

        [[nodiscard]] int ShapeCount() const
        {
            return m_Polygons + m_Circles + m_Capsules;
        }

    private:
        int m_Polygons{ 0 };
        int m_Circles{ 0 };
        int m_Capsules{ 0 };
        int m_Lines{ 0 };
    };
} // namespace

int main()
{
    auto createdWorld = World::Create();
    if (!createdWorld)
    {
        return 1;
    }

    World world = std::move(*createdWorld);
    auto ground = world.CreateOwnedBody(BodyDef{ .type = BodyType::Static });
    auto ball = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, 3.0f } });
    if (!ground || !ball ||
        !ground->CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(10.0f, 1.0f, Vec2{ 0.0f, -1.0f })) ||
        !ball->CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.5f }))
    {
        return 1;
    }

    for (int frame = 0; frame < 120; ++frame)
    {
        world.Step(1.0f / 60.0f);
    }

    CountingDraw draw;
    world.Draw(draw, DebugDrawOptions{ .drawContacts = true, .drawContactNormals = true });
    draw.Print();
    return draw.ShapeCount() == 2 ? 0 : 1;
}
