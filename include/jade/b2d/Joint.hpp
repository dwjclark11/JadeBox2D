#pragma once

#include "jade/b2d/Enums.hpp"
#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Transform.hpp"
#include "jade/b2d/Vec2.hpp"

#include <optional>
#include <utility>

namespace jade::b2d
{
    // Lower and upper bounds of a value
    struct FloatRange
    {
        float lower{ 0.0f };
        float upper{ 0.0f };

        [[nodiscard]] constexpr bool operator==(const FloatRange&) const noexcept = default;
    };

    // Advanced constraint softness
    struct ConstraintTuning
    {
        float hertz{ 0.0f };
        float dampingRatio{ 0.0f };

        [[nodiscard]] constexpr bool operator==(const ConstraintTuning&) const noexcept = default;
    };

    // Non-owning joint handle, calls on a stale or wrong typed handle are invalid
    class JointRef
    {
    public:
        constexpr JointRef() noexcept = default;

        constexpr explicit JointRef(JointId id) noexcept : m_Id{ id }
        {
        }

        [[nodiscard]] constexpr JointId GetId() const noexcept
        {
            return m_Id;
        }

        [[nodiscard]] bool IsValid() const noexcept;
        [[nodiscard]] JointType GetType() const noexcept;
        [[nodiscard]] WorldId GetWorldId() const noexcept;
        [[nodiscard]] BodyId GetBodyA() const noexcept;
        [[nodiscard]] BodyId GetBodyB() const noexcept;

        // Typed handle if this is a valid joint of that type, empty otherwise
        template <typename T>
        [[nodiscard]] std::optional<T> As() const noexcept
        {
            if (IsValid() && GetType() == T::Type)
            {
                return T{ m_Id };
            }

            return std::nullopt;
        }

        [[nodiscard]] Transform GetLocalFrameA() const noexcept;
        void SetLocalFrameA(const Transform& frame) const noexcept;
        [[nodiscard]] Transform GetLocalFrameB() const noexcept;
        void SetLocalFrameB(const Transform& frame) const noexcept;

        [[nodiscard]] bool GetCollideConnected() const noexcept;
        void SetCollideConnected(bool collide) const noexcept;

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

        void WakeBodies() const noexcept;

        // Force and torque the joint applied last step
        [[nodiscard]] Vec2 GetConstraintForce() const noexcept;
        [[nodiscard]] float GetConstraintTorque() const noexcept;
        // How far the joint is from satisfying its constraint
        [[nodiscard]] float GetLinearSeparation() const noexcept;
        [[nodiscard]] float GetAngularSeparation() const noexcept;

        [[nodiscard]] ConstraintTuning GetConstraintTuning() const noexcept;
        void SetConstraintTuning(float hertz, float dampingRatio) const noexcept;

        // Thresholds for joint events, see WorldRef::GetJointEvents
        [[nodiscard]] float GetForceThreshold() const noexcept;
        void SetForceThreshold(float threshold) const noexcept;
        [[nodiscard]] float GetTorqueThreshold() const noexcept;
        void SetTorqueThreshold(float threshold) const noexcept;

        void Destroy() const noexcept;

        [[nodiscard]] constexpr bool operator==(const JointRef&) const noexcept = default;

    protected:
        JointId m_Id{};
    };

    class DistanceJointRef : public JointRef
    {
    public:
        static constexpr JointType Type{ JointType::Distance };

        using JointRef::JointRef;

        void SetRestLength(float length) const noexcept;
        [[nodiscard]] float GetRestLength() const noexcept;
        [[nodiscard]] float GetCurrentLength() const noexcept;

        void EnableSpring(bool enable) const noexcept;
        [[nodiscard]] bool IsSpringEnabled() const noexcept;
        void SetSpringHertz(float hertz) const noexcept;
        [[nodiscard]] float GetSpringHertz() const noexcept;
        void SetSpringDampingRatio(float dampingRatio) const noexcept;
        [[nodiscard]] float GetSpringDampingRatio() const noexcept;
        // Lower is the tension limit, upper is the compression limit
        void SetSpringForceRange(float lower, float upper) const noexcept;
        [[nodiscard]] FloatRange GetSpringForceRange() const noexcept;
        [[nodiscard]] float GetSpringForce() const noexcept;

        void EnableLimit(bool enable) const noexcept;
        [[nodiscard]] bool IsLimitEnabled() const noexcept;
        void SetLimits(float minLength, float maxLength) const noexcept;
        [[nodiscard]] float GetLowerLimit() const noexcept;
        [[nodiscard]] float GetUpperLimit() const noexcept;

        void EnableMotor(bool enable) const noexcept;
        [[nodiscard]] bool IsMotorEnabled() const noexcept;
        void SetTargetMotorSpeed(float speed) const noexcept;
        [[nodiscard]] float GetTargetMotorSpeed() const noexcept;
        void SetMaxMotorForce(float force) const noexcept;
        [[nodiscard]] float GetMaxMotorForce() const noexcept;
        [[nodiscard]] float GetCurrentMotorForce() const noexcept;
    };

    class FilterJointRef : public JointRef
    {
    public:
        static constexpr JointType Type{ JointType::Filter };

        using JointRef::JointRef;
    };

    class MotorJointRef : public JointRef
    {
    public:
        static constexpr JointType Type{ JointType::Motor };

        using JointRef::JointRef;

        void SetLinearVelocity(Vec2 velocity) const noexcept;
        [[nodiscard]] Vec2 GetLinearVelocity() const noexcept;
        void SetAngularVelocity(float velocity) const noexcept;
        [[nodiscard]] float GetAngularVelocity() const noexcept;
        void SetMaxVelocityForce(float force) const noexcept;
        [[nodiscard]] float GetMaxVelocityForce() const noexcept;
        void SetMaxVelocityTorque(float torque) const noexcept;
        [[nodiscard]] float GetMaxVelocityTorque() const noexcept;

        void SetLinearHertz(float hertz) const noexcept;
        [[nodiscard]] float GetLinearHertz() const noexcept;
        void SetLinearDampingRatio(float dampingRatio) const noexcept;
        [[nodiscard]] float GetLinearDampingRatio() const noexcept;
        void SetAngularHertz(float hertz) const noexcept;
        [[nodiscard]] float GetAngularHertz() const noexcept;
        void SetAngularDampingRatio(float dampingRatio) const noexcept;
        [[nodiscard]] float GetAngularDampingRatio() const noexcept;
        void SetMaxSpringForce(float force) const noexcept;
        [[nodiscard]] float GetMaxSpringForce() const noexcept;
        void SetMaxSpringTorque(float torque) const noexcept;
        [[nodiscard]] float GetMaxSpringTorque() const noexcept;
    };

    class MoverJointRef : public JointRef
    {
    public:
        static constexpr JointType Type{ JointType::Mover };

        using JointRef::JointRef;

        void SetLinearVelocity(Vec2 velocity) const noexcept;
        [[nodiscard]] Vec2 GetLinearVelocity() const noexcept;
        void SetMaxVelocityForce(Vec2 force) const noexcept;
        [[nodiscard]] Vec2 GetMaxVelocityForce() const noexcept;
    };

    class PogoJointRef : public JointRef
    {
    public:
        static constexpr JointType Type{ JointType::Pogo };

        using JointRef::JointRef;

        void SetRestLength(float length) const noexcept;
        [[nodiscard]] float GetRestLength() const noexcept;
        void SetSpringHertz(float hertz) const noexcept;
        [[nodiscard]] float GetSpringHertz() const noexcept;
        void SetSpringDampingRatio(float dampingRatio) const noexcept;
        [[nodiscard]] float GetSpringDampingRatio() const noexcept;

        [[nodiscard]] float GetCurrentLength() const noexcept;
        [[nodiscard]] float GetCurrentSpeed() const noexcept;
        [[nodiscard]] float GetImpulse() const noexcept;
    };

    class PrismaticJointRef : public JointRef
    {
    public:
        static constexpr JointType Type{ JointType::Prismatic };

        using JointRef::JointRef;

        void EnableSpring(bool enable) const noexcept;
        [[nodiscard]] bool IsSpringEnabled() const noexcept;
        void SetSpringHertz(float hertz) const noexcept;
        [[nodiscard]] float GetSpringHertz() const noexcept;
        void SetSpringDampingRatio(float dampingRatio) const noexcept;
        [[nodiscard]] float GetSpringDampingRatio() const noexcept;
        void SetTargetTranslation(float translation) const noexcept;
        [[nodiscard]] float GetTargetTranslation() const noexcept;

        void EnableLimit(bool enable) const noexcept;
        [[nodiscard]] bool IsLimitEnabled() const noexcept;
        void SetLimits(float lower, float upper) const noexcept;
        [[nodiscard]] float GetLowerLimit() const noexcept;
        [[nodiscard]] float GetUpperLimit() const noexcept;

        void EnableMotor(bool enable) const noexcept;
        [[nodiscard]] bool IsMotorEnabled() const noexcept;
        void SetTargetMotorSpeed(float speed) const noexcept;
        [[nodiscard]] float GetTargetMotorSpeed() const noexcept;
        void SetMaxMotorForce(float force) const noexcept;
        [[nodiscard]] float GetMaxMotorForce() const noexcept;
        [[nodiscard]] float GetCurrentMotorForce() const noexcept;

        [[nodiscard]] float GetCurrentTranslation() const noexcept;
        [[nodiscard]] float GetCurrentSpeed() const noexcept;
    };

    class RevoluteJointRef : public JointRef
    {
    public:
        static constexpr JointType Type{ JointType::Revolute };

        using JointRef::JointRef;

        void EnableSpring(bool enable) const noexcept;
        [[nodiscard]] bool IsSpringEnabled() const noexcept;
        void SetSpringHertz(float hertz) const noexcept;
        [[nodiscard]] float GetSpringHertz() const noexcept;
        void SetSpringDampingRatio(float dampingRatio) const noexcept;
        [[nodiscard]] float GetSpringDampingRatio() const noexcept;
        void SetTargetAngle(float angle) const noexcept;
        [[nodiscard]] float GetTargetAngle() const noexcept;

        void EnableLimit(bool enable) const noexcept;
        [[nodiscard]] bool IsLimitEnabled() const noexcept;
        void SetLimits(float lower, float upper) const noexcept;
        [[nodiscard]] float GetLowerLimit() const noexcept;
        [[nodiscard]] float GetUpperLimit() const noexcept;

        void EnableMotor(bool enable) const noexcept;
        [[nodiscard]] bool IsMotorEnabled() const noexcept;
        void SetTargetMotorSpeed(float speed) const noexcept;
        [[nodiscard]] float GetTargetMotorSpeed() const noexcept;
        void SetMaxMotorTorque(float torque) const noexcept;
        [[nodiscard]] float GetMaxMotorTorque() const noexcept;
        [[nodiscard]] float GetCurrentMotorTorque() const noexcept;

        [[nodiscard]] float GetCurrentAngle() const noexcept;
        [[nodiscard]] float GetCurrentSpeed() const noexcept;
    };

    class WeldJointRef : public JointRef
    {
    public:
        static constexpr JointType Type{ JointType::Weld };

        using JointRef::JointRef;

        void SetLinearHertz(float hertz) const noexcept;
        [[nodiscard]] float GetLinearHertz() const noexcept;
        void SetLinearDampingRatio(float dampingRatio) const noexcept;
        [[nodiscard]] float GetLinearDampingRatio() const noexcept;
        void SetAngularHertz(float hertz) const noexcept;
        [[nodiscard]] float GetAngularHertz() const noexcept;
        void SetAngularDampingRatio(float dampingRatio) const noexcept;
        [[nodiscard]] float GetAngularDampingRatio() const noexcept;
    };

    class WheelJointRef : public JointRef
    {
    public:
        static constexpr JointType Type{ JointType::Wheel };

        using JointRef::JointRef;

        void EnableSpring(bool enable) const noexcept;
        [[nodiscard]] bool IsSpringEnabled() const noexcept;
        void SetSpringHertz(float hertz) const noexcept;
        [[nodiscard]] float GetSpringHertz() const noexcept;
        void SetSpringDampingRatio(float dampingRatio) const noexcept;
        [[nodiscard]] float GetSpringDampingRatio() const noexcept;

        void EnableLimit(bool enable) const noexcept;
        [[nodiscard]] bool IsLimitEnabled() const noexcept;
        void SetLimits(float lower, float upper) const noexcept;
        [[nodiscard]] float GetLowerLimit() const noexcept;
        [[nodiscard]] float GetUpperLimit() const noexcept;

        void EnableMotor(bool enable) const noexcept;
        [[nodiscard]] bool IsMotorEnabled() const noexcept;
        void SetTargetMotorSpeed(float speed) const noexcept;
        [[nodiscard]] float GetTargetMotorSpeed() const noexcept;
        void SetMaxMotorTorque(float torque) const noexcept;
        [[nodiscard]] float GetMaxMotorTorque() const noexcept;
        [[nodiscard]] float GetCurrentMotorTorque() const noexcept;
    };

    // Move-only owner, destroys the joint on scope exit, destroying a body already destroys its joints
    template <typename RefT>
    class OwnedJoint : public RefT
    {
    public:
        OwnedJoint() noexcept = default;
        OwnedJoint(const OwnedJoint&) = delete;
        OwnedJoint& operator=(const OwnedJoint&) = delete;

        OwnedJoint(OwnedJoint&& other) noexcept
        {
            this->m_Id = std::exchange(other.m_Id, JointId{});
        }

        OwnedJoint& operator=(OwnedJoint&& other) noexcept
        {
            if (this != &other)
            {
                Destroy();
                this->m_Id = std::exchange(other.m_Id, JointId{});
            }

            return *this;
        }

        ~OwnedJoint()
        {
            Destroy();
        }

        [[nodiscard]] static OwnedJoint Adopt(RefT ref) noexcept
        {
            OwnedJoint joint;
            joint.m_Id = ref.GetId();
            return joint;
        }

        [[nodiscard]] RefT Release() noexcept
        {
            return RefT{ std::exchange(this->m_Id, JointId{}) };
        }

        void Destroy() noexcept
        {
            JointRef::Destroy();
            this->m_Id = JointId{};
        }
    };

    using Joint = OwnedJoint<JointRef>;
    using DistanceJoint = OwnedJoint<DistanceJointRef>;
    using FilterJoint = OwnedJoint<FilterJointRef>;
    using MotorJoint = OwnedJoint<MotorJointRef>;
    using MoverJoint = OwnedJoint<MoverJointRef>;
    using PogoJoint = OwnedJoint<PogoJointRef>;
    using PrismaticJoint = OwnedJoint<PrismaticJointRef>;
    using RevoluteJoint = OwnedJoint<RevoluteJointRef>;
    using WeldJoint = OwnedJoint<WeldJointRef>;
    using WheelJoint = OwnedJoint<WheelJointRef>;

} // namespace jade::b2d
