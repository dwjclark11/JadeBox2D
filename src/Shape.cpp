#include "jade/b2d/Shape.hpp"

#include "Convert.hpp"
#include "ConvertChain.hpp"

#include <utility>

namespace jade::b2d
{
    bool ShapeRef::IsValid() const noexcept
    {
        return b2Shape_IsValid(detail::ToC(m_Id));
    }

    ShapeType ShapeRef::GetType() const noexcept
    {
        return static_cast<ShapeType>(b2Shape_GetType(detail::ToC(m_Id)));
    }

    BodyId ShapeRef::GetBodyId() const noexcept
    {
        return detail::FromC(b2Shape_GetBody(detail::ToC(m_Id)));
    }

    WorldId ShapeRef::GetWorldId() const noexcept
    {
        return detail::FromC(b2Shape_GetWorld(detail::ToC(m_Id)));
    }

    bool ShapeRef::IsSensor() const noexcept
    {
        return b2Shape_IsSensor(detail::ToC(m_Id));
    }

    void* ShapeRef::GetRawUserData() const noexcept
    {
        return b2Shape_GetUserData(detail::ToC(m_Id));
    }

    void ShapeRef::SetRawUserData(void* pUserData) const noexcept
    {
        b2Shape_SetUserData(detail::ToC(m_Id), pUserData);
    }

    float ShapeRef::GetDensity() const noexcept
    {
        return b2Shape_GetDensity(detail::ToC(m_Id));
    }

    void ShapeRef::SetDensity(float density, bool updateBodyMass) const noexcept
    {
        b2Shape_SetDensity(detail::ToC(m_Id), density, updateBodyMass);
    }

    float ShapeRef::GetFriction() const noexcept
    {
        return b2Shape_GetFriction(detail::ToC(m_Id));
    }

    void ShapeRef::SetFriction(float friction) const noexcept
    {
        b2Shape_SetFriction(detail::ToC(m_Id), friction);
    }

    float ShapeRef::GetRestitution() const noexcept
    {
        return b2Shape_GetRestitution(detail::ToC(m_Id));
    }

    void ShapeRef::SetRestitution(float restitution) const noexcept
    {
        b2Shape_SetRestitution(detail::ToC(m_Id), restitution);
    }

    Filter ShapeRef::GetFilter() const noexcept
    {
        return detail::FromC(b2Shape_GetFilter(detail::ToC(m_Id)));
    }

    void ShapeRef::SetFilter(const Filter& filter) const noexcept
    {
        b2Shape_SetFilter(detail::ToC(m_Id), detail::ToC(filter));
    }

    void ShapeRef::EnableSensorEvents(bool enable) const noexcept
    {
        b2Shape_EnableSensorEvents(detail::ToC(m_Id), enable);
    }

    std::vector<ShapeId> ShapeRef::GetSensorOverlaps() const
    {
        const int capacity = b2Shape_GetSensorCapacity(detail::ToC(m_Id));
        if (capacity <= 0)
        {
            return {};
        }

        std::vector<b2ShapeId> visitors(static_cast<std::size_t>(capacity));
        const int count = b2Shape_GetSensorData(detail::ToC(m_Id), visitors.data(), capacity);

        std::vector<ShapeId> result;
        result.reserve(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i)
        {
            result.push_back(detail::FromC(visitors[static_cast<std::size_t>(i)]));
        }

        return result;
    }

    bool ShapeRef::AreSensorEventsEnabled() const noexcept
    {
        return b2Shape_AreSensorEventsEnabled(detail::ToC(m_Id));
    }

    void ShapeRef::EnableContactEvents(bool enable) const noexcept
    {
        b2Shape_EnableContactEvents(detail::ToC(m_Id), enable);
    }

    bool ShapeRef::AreContactEventsEnabled() const noexcept
    {
        return b2Shape_AreContactEventsEnabled(detail::ToC(m_Id));
    }

    void ShapeRef::EnablePreSolveEvents(bool enable) const noexcept
    {
        b2Shape_EnablePreSolveEvents(detail::ToC(m_Id), enable);
    }

    bool ShapeRef::ArePreSolveEventsEnabled() const noexcept
    {
        return b2Shape_ArePreSolveEventsEnabled(detail::ToC(m_Id));
    }

    void ShapeRef::EnableHitEvents(bool enable) const noexcept
    {
        b2Shape_EnableHitEvents(detail::ToC(m_Id), enable);
    }

    bool ShapeRef::AreHitEventsEnabled() const noexcept
    {
        return b2Shape_AreHitEventsEnabled(detail::ToC(m_Id));
    }

    bool ShapeRef::TestPoint(Vec2 worldPoint) const noexcept
    {
        return b2Shape_TestPoint(detail::ToC(m_Id), detail::ToC(worldPoint));
    }

    std::optional<Circle> ShapeRef::GetCircle() const noexcept
    {
        if (GetType() != ShapeType::Circle)
        {
            return std::nullopt;
        }

        return detail::FromC(b2Shape_GetCircle(detail::ToC(m_Id)));
    }

    std::optional<Capsule> ShapeRef::GetCapsule() const noexcept
    {
        if (GetType() != ShapeType::Capsule)
        {
            return std::nullopt;
        }

        return detail::FromC(b2Shape_GetCapsule(detail::ToC(m_Id)));
    }

    std::optional<Segment> ShapeRef::GetSegment() const noexcept
    {
        if (GetType() != ShapeType::Segment)
        {
            return std::nullopt;
        }

        return detail::FromC(b2Shape_GetSegment(detail::ToC(m_Id)));
    }

    std::optional<Polygon> ShapeRef::GetPolygon() const noexcept
    {
        if (GetType() != ShapeType::Polygon)
        {
            return std::nullopt;
        }

        return detail::FromC(b2Shape_GetPolygon(detail::ToC(m_Id)));
    }

    std::optional<ChainSegment> ShapeRef::GetChainSegment() const noexcept
    {
        if (GetType() != ShapeType::ChainSegment)
        {
            return std::nullopt;
        }

        return detail::FromC(b2Shape_GetChainSegment(detail::ToC(m_Id)));
    }

    ChainId ShapeRef::GetParentChain() const noexcept
    {
        return detail::FromC(b2Shape_GetParentChain(detail::ToC(m_Id)));
    }

    void ShapeRef::Destroy(bool updateBodyMass) const noexcept
    {
        if (b2Shape_IsValid(detail::ToC(m_Id)))
        {
            b2DestroyShape(detail::ToC(m_Id), updateBodyMass);
        }
    }

    Shape::Shape(Shape&& other) noexcept
    {
        m_Id = std::exchange(other.m_Id, ShapeId{});
    }

    Shape& Shape::operator=(Shape&& other) noexcept
    {
        if (this != &other)
        {
            Destroy();
            m_Id = std::exchange(other.m_Id, ShapeId{});
        }

        return *this;
    }

    Shape::~Shape()
    {
        Destroy();
    }

    Shape Shape::Adopt(ShapeRef ref) noexcept
    {
        Shape shape;
        shape.m_Id = ref.GetId();
        return shape;
    }

    ShapeRef Shape::Release() noexcept
    {
        return ShapeRef{ std::exchange(m_Id, ShapeId{}) };
    }

    void Shape::Destroy(bool updateBodyMass) noexcept
    {
        ShapeRef::Destroy(updateBodyMass);
        m_Id = ShapeId{};
    }

} // namespace jade::b2d
