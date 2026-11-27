#pragma once

#include "jade/b2d/AABB.hpp"
#include "jade/b2d/Contact.hpp"
#include "jade/b2d/Enums.hpp"
#include "jade/b2d/Filter.hpp"
#include "jade/b2d/Geometry.hpp"
#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Query.hpp"
#include "jade/b2d/ShapeDef.hpp"
#include "jade/b2d/Vec2.hpp"

#include <cstdint>
#include <optional>
#include <vector>

namespace jade::b2d
{
    class ShapeRef
    {
    public:
        constexpr ShapeRef() noexcept = default;

        constexpr explicit ShapeRef(ShapeId id) noexcept : m_Id{ id }
        {
        }

        [[nodiscard]] constexpr ShapeId GetId() const noexcept
        {
            return m_Id;
        }

        [[nodiscard]] bool IsValid() const noexcept;
        [[nodiscard]] ShapeType GetType() const noexcept;
        [[nodiscard]] BodyId GetBodyId() const noexcept;
        [[nodiscard]] WorldId GetWorldId() const noexcept;
        [[nodiscard]] bool IsSensor() const noexcept;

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

        [[nodiscard]] std::uintptr_t GetUserDataValue() const noexcept
        {
            return reinterpret_cast<std::uintptr_t>(GetRawUserData());
        }

        void SetUserDataValue(std::uintptr_t value) const noexcept
        {
            SetRawUserData(reinterpret_cast<void*>(value));
        }

        [[nodiscard]] float GetDensity() const noexcept;
        void SetDensity(float density, bool updateBodyMass = true) const noexcept;
        [[nodiscard]] float GetFriction() const noexcept;
        void SetFriction(float friction) const noexcept;
        [[nodiscard]] float GetRestitution() const noexcept;
        void SetRestitution(float restitution) const noexcept;

        [[nodiscard]] Filter GetFilter() const noexcept;
        void SetFilter(const Filter& filter) const noexcept;

        void EnableSensorEvents(bool enable) const noexcept;
        [[nodiscard]] bool AreSensorEventsEnabled() const noexcept;
        void EnableContactEvents(bool enable) const noexcept;
        [[nodiscard]] bool AreContactEventsEnabled() const noexcept;
        void EnablePreSolveEvents(bool enable) const noexcept;
        [[nodiscard]] bool ArePreSolveEventsEnabled() const noexcept;
        void EnableHitEvents(bool enable) const noexcept;
        [[nodiscard]] bool AreHitEventsEnabled() const noexcept;

        // Shapes overlapping this sensor after the last step, entries may be destroyed so check IsValid
        [[nodiscard]] std::vector<ShapeId> GetSensorOverlaps() const;

        [[nodiscard]] bool TestPoint(Vec2 worldPoint) const noexcept;

        // Casts against this shape only, invalid input reports no hit
        [[nodiscard]] CastOutput CastRay(Vec2 origin, Vec2 translation) const noexcept;
        [[nodiscard]] Vec2 GetClosestPoint(Vec2 worldTarget) const noexcept;
        [[nodiscard]] AABB GetBounds() const noexcept;
        [[nodiscard]] MassData ComputeMassData() const noexcept;

        // Touching contacts only, empty for sensors and during Step
        [[nodiscard]] std::vector<ContactData> GetContacts() const;

        [[nodiscard]] SurfaceMaterial GetSurfaceMaterial() const noexcept;
        // Returns false and changes nothing when the material is invalid
        bool SetSurfaceMaterial(const SurfaceMaterial& material) const noexcept;
        [[nodiscard]] std::uint64_t GetUserMaterial() const noexcept;
        void SetUserMaterial(std::uint64_t material) const noexcept;

        // Applies air drag and lift from a wind velocity, circles, capsules and polygons on dynamic bodies only
        void ApplyWind(Vec2 wind, float drag, float lift, bool wake = true) const noexcept;

        // Replaces the geometry, the shape type changes to match, returns false for invalid geometry
        // Does nothing during Step, call UpdateMassFromShapes on the body afterwards if mass matters
        bool SetGeometry(const Circle& circle) const noexcept;
        bool SetGeometry(const Capsule& capsule) const noexcept;
        bool SetGeometry(const Segment& segment) const noexcept;
        bool SetGeometry(const Polygon& polygon) const noexcept;
        bool SetGeometry(const ChainSegment& chainSegment) const noexcept;

        [[nodiscard]] std::optional<Circle> GetCircle() const noexcept;
        [[nodiscard]] std::optional<Capsule> GetCapsule() const noexcept;
        [[nodiscard]] std::optional<Segment> GetSegment() const noexcept;
        [[nodiscard]] std::optional<Polygon> GetPolygon() const noexcept;
        [[nodiscard]] std::optional<ChainSegment> GetChainSegment() const noexcept;

        // Null unless this shape is a segment of a chain
        [[nodiscard]] ChainId GetParentChain() const noexcept;

        void Destroy(bool updateBodyMass = true) const noexcept;

        [[nodiscard]] constexpr bool operator==(const ShapeRef&) const noexcept = default;

    protected:
        ShapeId m_Id{};
    };

    class Shape : public ShapeRef
    {
    public:
        Shape() noexcept = default;
        Shape(const Shape&) = delete;
        Shape& operator=(const Shape&) = delete;
        Shape(Shape&& other) noexcept;
        Shape& operator=(Shape&& other) noexcept;
        ~Shape();

        [[nodiscard]] static Shape Adopt(ShapeRef ref) noexcept;

        [[nodiscard]] ShapeRef Release() noexcept;
        void Destroy(bool updateBodyMass = true) noexcept;
    };

} // namespace jade::b2d
