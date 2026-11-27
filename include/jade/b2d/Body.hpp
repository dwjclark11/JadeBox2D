#pragma once

#include "jade/b2d/AABB.hpp"
#include "jade/b2d/BodyDef.hpp"
#include "jade/b2d/Chain.hpp"
#include "jade/b2d/Enums.hpp"
#include "jade/b2d/Error.hpp"
#include "jade/b2d/Geometry.hpp"
#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Joint.hpp"
#include "jade/b2d/Rot.hpp"
#include "jade/b2d/Shape.hpp"
#include "jade/b2d/ShapeDef.hpp"
#include "jade/b2d/Transform.hpp"
#include "jade/b2d/Vec2.hpp"

#include <cstdint>
#include <vector>

namespace jade::b2d
{
    class Body;

    class BodyRef
    {
    public:
        constexpr BodyRef() noexcept = default;

        constexpr explicit BodyRef(BodyId id) noexcept : m_Id{ id }
        {
        }

        [[nodiscard]] constexpr BodyId GetId() const noexcept
        {
            return m_Id;
        }

        [[nodiscard]] bool IsValid() const noexcept;
        [[nodiscard]] WorldId GetWorldId() const noexcept;

        [[nodiscard]] BodyType GetType() const noexcept;
        void SetType(BodyType type) const noexcept;

        [[nodiscard]] const char* GetName() const noexcept;
        void SetName(const char* pName) const noexcept;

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

        [[nodiscard]] Vec2 GetPosition() const noexcept;
        [[nodiscard]] Rot GetRotation() const noexcept;
        [[nodiscard]] Transform GetTransform() const noexcept;
        void SetTransform(Vec2 position, Rot rotation) const noexcept;

        [[nodiscard]] Vec2 GetLocalPoint(Vec2 worldPoint) const noexcept;
        [[nodiscard]] Vec2 GetWorldPoint(Vec2 localPoint) const noexcept;
        [[nodiscard]] Vec2 GetLocalVector(Vec2 worldVector) const noexcept;
        [[nodiscard]] Vec2 GetWorldVector(Vec2 localVector) const noexcept;

        [[nodiscard]] Vec2 GetLinearVelocity() const noexcept;
        [[nodiscard]] float GetAngularVelocity() const noexcept;
        void SetLinearVelocity(Vec2 velocity) const noexcept;
        void SetAngularVelocity(float velocity) const noexcept;
        [[nodiscard]] Vec2 GetLocalPointVelocity(Vec2 localPoint) const noexcept;
        [[nodiscard]] Vec2 GetWorldPointVelocity(Vec2 worldPoint) const noexcept;

        void ApplyForce(Vec2 force, Vec2 worldPoint, bool wake = true) const noexcept;
        void ApplyForceToCenter(Vec2 force, bool wake = true) const noexcept;
        void ApplyTorque(float torque, bool wake = true) const noexcept;
        void ClearForces() const noexcept;
        void ApplyLinearImpulse(Vec2 impulse, Vec2 worldPoint, bool wake = true) const noexcept;
        void ApplyLinearImpulseToCenter(Vec2 impulse, bool wake = true) const noexcept;
        void ApplyAngularImpulse(float impulse, bool wake = true) const noexcept;

        [[nodiscard]] float GetMass() const noexcept;
        [[nodiscard]] float GetRotationalInertia() const noexcept;
        [[nodiscard]] Vec2 GetLocalCenter() const noexcept;
        [[nodiscard]] Vec2 GetWorldCenter() const noexcept;
        [[nodiscard]] MassData GetMassData() const noexcept;
        void SetMassData(const MassData& massData) const noexcept;
        void UpdateMassFromShapes() const noexcept;

        [[nodiscard]] float GetLinearDamping() const noexcept;
        void SetLinearDamping(float damping) const noexcept;
        [[nodiscard]] float GetAngularDamping() const noexcept;
        void SetAngularDamping(float damping) const noexcept;
        [[nodiscard]] float GetGravityScale() const noexcept;
        void SetGravityScale(float scale) const noexcept;

        [[nodiscard]] bool IsAwake() const noexcept;
        void SetAwake(bool awake) const noexcept;
        [[nodiscard]] bool IsSleepingEnabled() const noexcept;
        void EnableSleeping(bool enable) const noexcept;
        [[nodiscard]] float GetSleepThreshold() const noexcept;
        void SetSleepThreshold(float threshold) const noexcept;

        [[nodiscard]] bool IsEnabled() const noexcept;
        void Enable() const noexcept;
        void Disable() const noexcept;

        [[nodiscard]] MotionLocks GetMotionLocks() const noexcept;
        void SetMotionLocks(const MotionLocks& locks) const noexcept;

        [[nodiscard]] bool IsBullet() const noexcept;
        void SetBullet(bool bullet) const noexcept;

        [[nodiscard]] int GetShapeCount() const noexcept;
        [[nodiscard]] std::vector<ShapeRef> GetShapes() const;
        [[nodiscard]] AABB ComputeBounds() const noexcept;

        [[nodiscard]] int GetJointCount() const noexcept;
        [[nodiscard]] std::vector<JointRef> GetJoints() const;

        // Touching contacts only, empty during Step
        [[nodiscard]] std::vector<ContactData> GetContacts() const;
        // Sets the flag on every shape of the body, shapes created later use their own def
        void EnableContactEvents(bool enable) const noexcept;
        void EnableHitEvents(bool enable) const noexcept;
        [[nodiscard]] bool IsContactRecyclingEnabled() const noexcept;
        void EnableContactRecycling(bool enable) const noexcept;

        // Distance from the shapes to the center of mass
        [[nodiscard]] float GetMinExtent() const noexcept;
        [[nodiscard]] float GetMaxExtent() const noexcept;
        // Conservative distance from the shapes to the body origin
        [[nodiscard]] float GetMaxExtentFromOrigin() const noexcept;

        // Continuous collision safety factor, negative or invalid values are ignored
        [[nodiscard]] float GetSafetyFactor() const noexcept;
        void SetSafetyFactor(float safetyFactor) const noexcept;

        // Sets velocities to reach the target in timeStep, for kinematic bodies, invalid input is ignored
        void SetTargetTransform(const Transform& target, float timeStep, bool wake = true) const noexcept;
        // Wakes bodies touching this one, also works for static bodies
        void WakeTouching() const noexcept;

        [[nodiscard]] Result<Shape> CreateOwnedShape(const ShapeDef& def, const Circle& geometry) const;
        [[nodiscard]] Result<Shape> CreateOwnedShape(const ShapeDef& def, const Capsule& geometry) const;
        [[nodiscard]] Result<Shape> CreateOwnedShape(const ShapeDef& def, const Segment& geometry) const;
        [[nodiscard]] Result<Shape> CreateOwnedShape(const ShapeDef& def, const Polygon& geometry) const;
        // Standalone one sided segment, not part of a chain
        [[nodiscard]] Result<Shape> CreateOwnedShape(const ShapeDef& def, const ChainSegment& geometry) const;

        [[nodiscard]] Result<ShapeRef> CreateShape(const ShapeDef& def, const Circle& geometry) const;
        [[nodiscard]] Result<ShapeRef> CreateShape(const ShapeDef& def, const Capsule& geometry) const;
        [[nodiscard]] Result<ShapeRef> CreateShape(const ShapeDef& def, const Segment& geometry) const;
        [[nodiscard]] Result<ShapeRef> CreateShape(const ShapeDef& def, const Polygon& geometry) const;
        [[nodiscard]] Result<ShapeRef> CreateShape(const ShapeDef& def, const ChainSegment& geometry) const;

        // Chains are for static terrain, they create one segment shape per edge
        [[nodiscard]] Result<Chain> CreateOwnedChain(const ChainDef& def) const;
        [[nodiscard]] Result<ChainRef> CreateChain(const ChainDef& def) const;

        void Destroy() const noexcept;

        [[nodiscard]] constexpr bool operator==(const BodyRef&) const noexcept = default;


    protected:
        BodyId m_Id{};
    };

    class Body : public BodyRef
    {
    public:
        Body() noexcept = default;
        Body(const Body&) = delete;
        Body& operator=(const Body&) = delete;
        Body(Body&& other) noexcept;
        Body& operator=(Body&& other) noexcept;
        ~Body();

        [[nodiscard]] static Result<Body> Create(WorldId world, const BodyDef& def);
        [[nodiscard]] static Body Adopt(BodyRef ref) noexcept;

        [[nodiscard]] BodyRef Release() noexcept;
        void Destroy() noexcept;
    };
} // namespace jade::b2d
