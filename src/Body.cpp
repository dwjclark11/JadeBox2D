#include "jade/b2d/Body.hpp"

#include "Convert.hpp"
#include "ConvertChain.hpp"
#include "ConvertJoint.hpp"

#include <utility>

namespace jade::b2d
{
    namespace
    {
        template <typename Geometry, typename CreateFn>
        Result<ShapeRef> CreateShapeImpl(BodyId bodyId, const ShapeDef& def, const Geometry& geometry,
                                         CreateFn createFn)
        {
            if (!b2Body_IsValid(detail::ToC(bodyId)))
            {
                return std::unexpected{ Error::InvalidHandle };
            }

            if (!detail::IsValid(def))
            {
                return std::unexpected{ Error::InvalidDefinition };
            }

            if (!detail::IsValid(geometry))
            {
                return std::unexpected{ Error::InvalidGeometry };
            }

            const b2ShapeDef cDef = detail::ToC(def);
            const auto cGeometry = detail::ToC(geometry);
            const b2ShapeId id = createFn(detail::ToC(bodyId), &cDef, &cGeometry);
            if (B2_IS_NULL(id))
            {
                return std::unexpected{ Error::CreationFailed };
            }

            return ShapeRef{ detail::FromC(id) };
        }

        template <typename Geometry, typename CreateFn>
        Result<Shape> CreateOwnedShapeImpl(BodyId bodyId, const ShapeDef& def, const Geometry& geometry,
                                           CreateFn createFn)
        {
            Result<ShapeRef> ref = CreateShapeImpl(bodyId, def, geometry, createFn);
            if (!ref)
            {
                return std::unexpected{ ref.error() };
            }

            return Shape::Adopt(*ref);
        }
    } // namespace

    bool BodyRef::IsValid() const noexcept
    {
        return b2Body_IsValid(detail::ToC(m_Id));
    }

    WorldId BodyRef::GetWorldId() const noexcept
    {
        return detail::FromC(b2Body_GetWorld(detail::ToC(m_Id)));
    }

    BodyType BodyRef::GetType() const noexcept
    {
        return static_cast<BodyType>(b2Body_GetType(detail::ToC(m_Id)));
    }

    void BodyRef::SetType(BodyType type) const noexcept
    {
        b2Body_SetType(detail::ToC(m_Id), static_cast<b2BodyType>(type));
    }

    const char* BodyRef::GetName() const noexcept
    {
        return b2Body_GetName(detail::ToC(m_Id));
    }

    void BodyRef::SetName(const char* pName) const noexcept
    {
        b2Body_SetName(detail::ToC(m_Id), pName);
    }

    void* BodyRef::GetRawUserData() const noexcept
    {
        return b2Body_GetUserData(detail::ToC(m_Id));
    }

    void BodyRef::SetRawUserData(void* pUserData) const noexcept
    {
        b2Body_SetUserData(detail::ToC(m_Id), pUserData);
    }

    Vec2 BodyRef::GetPosition() const noexcept
    {
        return detail::FromC(b2Body_GetPosition(detail::ToC(m_Id)));
    }

    Rot BodyRef::GetRotation() const noexcept
    {
        return detail::FromC(b2Body_GetRotation(detail::ToC(m_Id)));
    }

    Transform BodyRef::GetTransform() const noexcept
    {
        return detail::FromC(b2Body_GetTransform(detail::ToC(m_Id)));
    }

    void BodyRef::SetTransform(Vec2 position, Rot rotation) const noexcept
    {
        b2Body_SetTransform(detail::ToC(m_Id), detail::ToC(position), detail::ToC(rotation));
    }

    Vec2 BodyRef::GetLocalPoint(Vec2 worldPoint) const noexcept
    {
        return detail::FromC(b2Body_GetLocalPoint(detail::ToC(m_Id), detail::ToC(worldPoint)));
    }

    Vec2 BodyRef::GetWorldPoint(Vec2 localPoint) const noexcept
    {
        return detail::FromC(b2Body_GetWorldPoint(detail::ToC(m_Id), detail::ToC(localPoint)));
    }

    Vec2 BodyRef::GetLocalVector(Vec2 worldVector) const noexcept
    {
        return detail::FromC(b2Body_GetLocalVector(detail::ToC(m_Id), detail::ToC(worldVector)));
    }

    Vec2 BodyRef::GetWorldVector(Vec2 localVector) const noexcept
    {
        return detail::FromC(b2Body_GetWorldVector(detail::ToC(m_Id), detail::ToC(localVector)));
    }

    Vec2 BodyRef::GetLinearVelocity() const noexcept
    {
        return detail::FromC(b2Body_GetLinearVelocity(detail::ToC(m_Id)));
    }

    float BodyRef::GetAngularVelocity() const noexcept
    {
        return b2Body_GetAngularVelocity(detail::ToC(m_Id));
    }

    void BodyRef::SetLinearVelocity(Vec2 velocity) const noexcept
    {
        b2Body_SetLinearVelocity(detail::ToC(m_Id), detail::ToC(velocity));
    }

    void BodyRef::SetAngularVelocity(float velocity) const noexcept
    {
        b2Body_SetAngularVelocity(detail::ToC(m_Id), velocity);
    }

    Vec2 BodyRef::GetLocalPointVelocity(Vec2 localPoint) const noexcept
    {
        return detail::FromC(b2Body_GetLocalPointVelocity(detail::ToC(m_Id), detail::ToC(localPoint)));
    }

    Vec2 BodyRef::GetWorldPointVelocity(Vec2 worldPoint) const noexcept
    {
        return detail::FromC(b2Body_GetWorldPointVelocity(detail::ToC(m_Id), detail::ToC(worldPoint)));
    }

    void BodyRef::ApplyForce(Vec2 force, Vec2 worldPoint, bool wake) const noexcept
    {
        b2Body_ApplyForce(detail::ToC(m_Id), detail::ToC(force), detail::ToC(worldPoint), wake);
    }

    void BodyRef::ApplyForceToCenter(Vec2 force, bool wake) const noexcept
    {
        b2Body_ApplyForceToCenter(detail::ToC(m_Id), detail::ToC(force), wake);
    }

    void BodyRef::ApplyTorque(float torque, bool wake) const noexcept
    {
        b2Body_ApplyTorque(detail::ToC(m_Id), torque, wake);
    }

    void BodyRef::ClearForces() const noexcept
    {
        b2Body_ClearForces(detail::ToC(m_Id));
    }

    void BodyRef::ApplyLinearImpulse(Vec2 impulse, Vec2 worldPoint, bool wake) const noexcept
    {
        b2Body_ApplyLinearImpulse(detail::ToC(m_Id), detail::ToC(impulse), detail::ToC(worldPoint), wake);
    }

    void BodyRef::ApplyLinearImpulseToCenter(Vec2 impulse, bool wake) const noexcept
    {
        b2Body_ApplyLinearImpulseToCenter(detail::ToC(m_Id), detail::ToC(impulse), wake);
    }

    void BodyRef::ApplyAngularImpulse(float impulse, bool wake) const noexcept
    {
        b2Body_ApplyAngularImpulse(detail::ToC(m_Id), impulse, wake);
    }

    float BodyRef::GetMass() const noexcept
    {
        return b2Body_GetMass(detail::ToC(m_Id));
    }

    float BodyRef::GetRotationalInertia() const noexcept
    {
        return b2Body_GetRotationalInertia(detail::ToC(m_Id));
    }

    Vec2 BodyRef::GetLocalCenter() const noexcept
    {
        return detail::FromC(b2Body_GetLocalCenter(detail::ToC(m_Id)));
    }

    Vec2 BodyRef::GetWorldCenter() const noexcept
    {
        return detail::FromC(b2Body_GetWorldCenter(detail::ToC(m_Id)));
    }

    MassData BodyRef::GetMassData() const noexcept
    {
        return detail::FromC(b2Body_GetMassData(detail::ToC(m_Id)));
    }

    void BodyRef::SetMassData(const MassData& massData) const noexcept
    {
        b2Body_SetMassData(detail::ToC(m_Id), detail::ToC(massData));
    }

    void BodyRef::UpdateMassFromShapes() const noexcept
    {
        b2Body_UpdateMassFromShapes(detail::ToC(m_Id));
    }

    float BodyRef::GetLinearDamping() const noexcept
    {
        return b2Body_GetLinearDamping(detail::ToC(m_Id));
    }

    void BodyRef::SetLinearDamping(float damping) const noexcept
    {
        b2Body_SetLinearDamping(detail::ToC(m_Id), damping);
    }

    float BodyRef::GetAngularDamping() const noexcept
    {
        return b2Body_GetAngularDamping(detail::ToC(m_Id));
    }

    void BodyRef::SetAngularDamping(float damping) const noexcept
    {
        b2Body_SetAngularDamping(detail::ToC(m_Id), damping);
    }

    float BodyRef::GetGravityScale() const noexcept
    {
        return b2Body_GetGravityScale(detail::ToC(m_Id));
    }

    void BodyRef::SetGravityScale(float scale) const noexcept
    {
        b2Body_SetGravityScale(detail::ToC(m_Id), scale);
    }

    bool BodyRef::IsAwake() const noexcept
    {
        return b2Body_IsAwake(detail::ToC(m_Id));
    }

    void BodyRef::SetAwake(bool awake) const noexcept
    {
        b2Body_SetAwake(detail::ToC(m_Id), awake);
    }

    bool BodyRef::IsSleepingEnabled() const noexcept
    {
        return b2Body_IsSleepingEnabled(detail::ToC(m_Id));
    }

    void BodyRef::EnableSleeping(bool enable) const noexcept
    {
        b2Body_EnableSleeping(detail::ToC(m_Id), enable);
    }

    float BodyRef::GetSleepThreshold() const noexcept
    {
        return b2Body_GetSleepThreshold(detail::ToC(m_Id));
    }

    void BodyRef::SetSleepThreshold(float threshold) const noexcept
    {
        b2Body_SetSleepThreshold(detail::ToC(m_Id), threshold);
    }

    bool BodyRef::IsEnabled() const noexcept
    {
        return b2Body_IsEnabled(detail::ToC(m_Id));
    }

    void BodyRef::Enable() const noexcept
    {
        b2Body_Enable(detail::ToC(m_Id));
    }

    void BodyRef::Disable() const noexcept
    {
        b2Body_Disable(detail::ToC(m_Id));
    }

    MotionLocks BodyRef::GetMotionLocks() const noexcept
    {
        return detail::FromC(b2Body_GetMotionLocks(detail::ToC(m_Id)));
    }

    void BodyRef::SetMotionLocks(const MotionLocks& locks) const noexcept
    {
        b2Body_SetMotionLocks(detail::ToC(m_Id), detail::ToC(locks));
    }

    bool BodyRef::IsBullet() const noexcept
    {
        return b2Body_IsBullet(detail::ToC(m_Id));
    }

    void BodyRef::SetBullet(bool bullet) const noexcept
    {
        b2Body_SetBullet(detail::ToC(m_Id), bullet);
    }

    int BodyRef::GetShapeCount() const noexcept
    {
        return b2Body_GetShapeCount(detail::ToC(m_Id));
    }

    std::vector<ShapeRef> BodyRef::GetShapes() const
    {
        const int count = b2Body_GetShapeCount(detail::ToC(m_Id));
        std::vector<b2ShapeId> raw(static_cast<std::size_t>(count));
        const int written = b2Body_GetShapes(detail::ToC(m_Id), raw.data(), count);

        std::vector<ShapeRef> shapes;
        shapes.reserve(static_cast<std::size_t>(written));
        for (int i = 0; i < written; ++i)
        {
            shapes.emplace_back(detail::FromC(raw[static_cast<std::size_t>(i)]));
        }

        return shapes;
    }

    AABB BodyRef::ComputeBounds() const noexcept
    {
        return detail::FromC(b2Body_ComputeBounds(detail::ToC(m_Id)));
    }

    int BodyRef::GetJointCount() const noexcept
    {
        return b2Body_GetJointCount(detail::ToC(m_Id));
    }

    std::vector<JointRef> BodyRef::GetJoints() const
    {
        const int count = b2Body_GetJointCount(detail::ToC(m_Id));
        std::vector<b2JointId> raw(static_cast<std::size_t>(count));
        const int written = b2Body_GetJoints(detail::ToC(m_Id), raw.data(), count);

        std::vector<JointRef> joints;
        joints.reserve(static_cast<std::size_t>(written));
        for (int i = 0; i < written; ++i)
        {
            joints.emplace_back(detail::FromC(raw[static_cast<std::size_t>(i)]));
        }

        return joints;
    }

    Result<Shape> BodyRef::CreateOwnedShape(const ShapeDef& def, const Circle& geometry) const
    {
        return CreateOwnedShapeImpl(m_Id, def, geometry, &b2CreateCircleShape);
    }

    Result<Shape> BodyRef::CreateOwnedShape(const ShapeDef& def, const Capsule& geometry) const
    {
        return CreateOwnedShapeImpl(m_Id, def, geometry, &b2CreateCapsuleShape);
    }

    Result<Shape> BodyRef::CreateOwnedShape(const ShapeDef& def, const Segment& geometry) const
    {
        return CreateOwnedShapeImpl(m_Id, def, geometry, &b2CreateSegmentShape);
    }

    Result<Shape> BodyRef::CreateOwnedShape(const ShapeDef& def, const Polygon& geometry) const
    {
        return CreateOwnedShapeImpl(m_Id, def, geometry, &b2CreatePolygonShape);
    }

    Result<Shape> BodyRef::CreateOwnedShape(const ShapeDef& def, const ChainSegment& geometry) const
    {
        return CreateOwnedShapeImpl(m_Id, def, geometry, &b2CreateChainSegmentShape);
    }

    Result<ShapeRef> BodyRef::CreateShape(const ShapeDef& def, const Circle& geometry) const
    {
        return CreateShapeImpl(m_Id, def, geometry, &b2CreateCircleShape);
    }

    Result<ShapeRef> BodyRef::CreateShape(const ShapeDef& def, const Capsule& geometry) const
    {
        return CreateShapeImpl(m_Id, def, geometry, &b2CreateCapsuleShape);
    }

    Result<ShapeRef> BodyRef::CreateShape(const ShapeDef& def, const Segment& geometry) const
    {
        return CreateShapeImpl(m_Id, def, geometry, &b2CreateSegmentShape);
    }

    Result<ShapeRef> BodyRef::CreateShape(const ShapeDef& def, const Polygon& geometry) const
    {
        return CreateShapeImpl(m_Id, def, geometry, &b2CreatePolygonShape);
    }

    Result<ShapeRef> BodyRef::CreateShape(const ShapeDef& def, const ChainSegment& geometry) const
    {
        return CreateShapeImpl(m_Id, def, geometry, &b2CreateChainSegmentShape);
    }

    void BodyRef::Destroy() const noexcept
    {
        if (b2Body_IsValid(detail::ToC(m_Id)))
        {
            b2DestroyBody(detail::ToC(m_Id));
        }
    }

    Body::Body(Body&& other) noexcept
    {
        m_Id = std::exchange(other.m_Id, BodyId{});
    }

    Body& Body::operator=(Body&& other) noexcept
    {
        if (this != &other)
        {
            Destroy();
            m_Id = std::exchange(other.m_Id, BodyId{});
        }

        return *this;
    }

    Body::~Body()
    {
        Destroy();
    }

    Result<Body> Body::Create(WorldId world, const BodyDef& def)
    {
        if (!b2World_IsValid(detail::ToC(world)))
        {
            return std::unexpected{ Error::InvalidHandle };
        }

        if (!detail::IsValid(def))
        {
            return std::unexpected{ Error::InvalidDefinition };
        }

        const b2BodyDef cDef = detail::ToC(def);
        const b2BodyId id = b2CreateBody(detail::ToC(world), &cDef);
        if (B2_IS_NULL(id))
        {
            return std::unexpected{ Error::CreationFailed };
        }

        return Adopt(BodyRef{ detail::FromC(id) });
    }

    Body Body::Adopt(BodyRef ref) noexcept
    {
        Body body;
        body.m_Id = ref.GetId();
        return body;
    }

    BodyRef Body::Release() noexcept
    {
        return BodyRef{ std::exchange(m_Id, BodyId{}) };
    }

    void Body::Destroy() noexcept
    {
        BodyRef::Destroy();
        m_Id = BodyId{};
    }

} // namespace jade::b2d
