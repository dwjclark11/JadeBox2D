#pragma once

#include "jade/b2d/AABB.hpp"
#include "jade/b2d/BodyDef.hpp"
#include "jade/b2d/Enums.hpp"
#include "jade/b2d/Filter.hpp"
#include "jade/b2d/Geometry.hpp"
#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Rot.hpp"
#include "jade/b2d/ShapeDef.hpp"
#include "jade/b2d/Transform.hpp"
#include "jade/b2d/Vec2.hpp"
#include "jade/b2d/WorldDef.hpp"

#include <box2d/box2d.h>

#include <bit>
#include <cstddef>

#if defined(BOX2D_DOUBLE_PRECISION)
#error "jade_b2d supports single precision Box2D only"
#endif

namespace jade::b2d::detail
{
    static_assert(sizeof(Vec2) == sizeof(b2Vec2) && alignof(Vec2) == alignof(b2Vec2));
    static_assert(offsetof(Vec2, x) == offsetof(b2Vec2, x) && offsetof(Vec2, y) == offsetof(b2Vec2, y));
    static_assert(sizeof(Rot) == sizeof(b2Rot) && alignof(Rot) == alignof(b2Rot));
    static_assert(offsetof(Rot, c) == offsetof(b2Rot, c) && offsetof(Rot, s) == offsetof(b2Rot, s));
    static_assert(sizeof(Transform) == sizeof(b2Transform) && alignof(Transform) == alignof(b2Transform));
    static_assert(offsetof(Transform, p) == offsetof(b2Transform, p) &&
                  offsetof(Transform, q) == offsetof(b2Transform, q));
    static_assert(sizeof(AABB) == sizeof(b2AABB) && alignof(AABB) == alignof(b2AABB));
    static_assert(offsetof(AABB, lower) == offsetof(b2AABB, lowerBound) &&
                  offsetof(AABB, upper) == offsetof(b2AABB, upperBound));
    static_assert(sizeof(Circle) == sizeof(b2Circle) && offsetof(Circle, radius) == offsetof(b2Circle, radius));
    static_assert(sizeof(Capsule) == sizeof(b2Capsule) && offsetof(Capsule, radius) == offsetof(b2Capsule, radius));
    static_assert(sizeof(Segment) == sizeof(b2Segment) && offsetof(Segment, point2) == offsetof(b2Segment, point2));
    static_assert(sizeof(MassData) == sizeof(b2MassData));
    static_assert(offsetof(MassData, center) == offsetof(b2MassData, center));
    static_assert(offsetof(MassData, rotationalInertia) == offsetof(b2MassData, rotationalInertia));
    static_assert(sizeof(Polygon) == sizeof(b2Polygon) && alignof(Polygon) == alignof(b2Polygon));
    static_assert(MaxPolygonVertices == B2_MAX_POLYGON_VERTICES);
    static_assert(sizeof(WorldId) == sizeof(b2WorldId) && alignof(WorldId) == alignof(b2WorldId));
    static_assert(sizeof(BodyId) == sizeof(b2BodyId) && alignof(BodyId) == alignof(b2BodyId));
    static_assert(sizeof(ShapeId) == sizeof(b2ShapeId) && alignof(ShapeId) == alignof(b2ShapeId));
    static_assert(sizeof(ChainId) == sizeof(b2ChainId) && alignof(ChainId) == alignof(b2ChainId));
    static_assert(sizeof(JointId) == sizeof(b2JointId) && alignof(JointId) == alignof(b2JointId));
    static_assert(sizeof(ContactId) == sizeof(b2ContactId) && alignof(ContactId) == alignof(b2ContactId));
    static_assert(sizeof(MotionLocks) == sizeof(b2MotionLocks));
    static_assert(static_cast<int>(BodyType::Static) == b2_staticBody);
    static_assert(static_cast<int>(BodyType::Kinematic) == b2_kinematicBody);
    static_assert(static_cast<int>(BodyType::Dynamic) == b2_dynamicBody);
    static_assert(static_cast<int>(ShapeType::Circle) == b2_circleShape);
    static_assert(static_cast<int>(ShapeType::Capsule) == b2_capsuleShape);
    static_assert(static_cast<int>(ShapeType::Segment) == b2_segmentShape);
    static_assert(static_cast<int>(ShapeType::Polygon) == b2_polygonShape);
    static_assert(static_cast<int>(ShapeType::ChainSegment) == b2_chainSegmentShape);
    static_assert(DefaultCategoryBits == B2_DEFAULT_CATEGORY_BITS);
    static_assert(DefaultMaskBits == B2_DEFAULT_MASK_BITS);

    template <typename To, typename From>
    [[nodiscard]] constexpr To Cast(const From& value) noexcept
    {
        static_assert(sizeof(To) == sizeof(From));
        return std::bit_cast<To>(value);
    }

    [[nodiscard]] inline b2Vec2 ToC(Vec2 v) noexcept
    {
        return Cast<b2Vec2>(v);
    }

    [[nodiscard]] inline Vec2 FromC(b2Vec2 v) noexcept
    {
        return Cast<Vec2>(v);
    }

    [[nodiscard]] inline b2Rot ToC(Rot q) noexcept
    {
        return Cast<b2Rot>(q);
    }

    [[nodiscard]] inline Rot FromC(b2Rot q) noexcept
    {
        return Cast<Rot>(q);
    }

    [[nodiscard]] inline b2Transform ToC(const Transform& t) noexcept
    {
        return Cast<b2Transform>(t);
    }

    [[nodiscard]] inline Transform FromC(const b2Transform& t) noexcept
    {
        return Cast<Transform>(t);
    }

    [[nodiscard]] inline AABB FromC(const b2AABB& box) noexcept
    {
        return Cast<AABB>(box);
    }

    [[nodiscard]] inline b2WorldId ToC(WorldId id) noexcept
    {
        return Cast<b2WorldId>(id);
    }

    [[nodiscard]] inline WorldId FromC(b2WorldId id) noexcept
    {
        return Cast<WorldId>(id);
    }

    [[nodiscard]] inline b2BodyId ToC(BodyId id) noexcept
    {
        return Cast<b2BodyId>(id);
    }

    [[nodiscard]] inline BodyId FromC(b2BodyId id) noexcept
    {
        return Cast<BodyId>(id);
    }

    [[nodiscard]] inline b2ShapeId ToC(ShapeId id) noexcept
    {
        return Cast<b2ShapeId>(id);
    }

    [[nodiscard]] inline ShapeId FromC(b2ShapeId id) noexcept
    {
        return Cast<ShapeId>(id);
    }

    [[nodiscard]] inline b2Filter ToC(const Filter& f) noexcept
    {
        return { f.categoryBits, f.maskBits, f.groupIndex };
    }

    [[nodiscard]] inline Filter FromC(const b2Filter& f) noexcept
    {
        return { f.categoryBits, f.maskBits, f.groupIndex };
    }

    [[nodiscard]] inline b2Circle ToC(const Circle& c) noexcept
    {
        return Cast<b2Circle>(c);
    }

    [[nodiscard]] inline Circle FromC(const b2Circle& c) noexcept
    {
        return Cast<Circle>(c);
    }

    [[nodiscard]] inline b2Capsule ToC(const Capsule& c) noexcept
    {
        return Cast<b2Capsule>(c);
    }

    [[nodiscard]] inline Capsule FromC(const b2Capsule& c) noexcept
    {
        return Cast<Capsule>(c);
    }

    [[nodiscard]] inline b2Segment ToC(const Segment& s) noexcept
    {
        return Cast<b2Segment>(s);
    }

    [[nodiscard]] inline Segment FromC(const b2Segment& s) noexcept
    {
        return Cast<Segment>(s);
    }

    [[nodiscard]] inline b2Polygon ToC(const Polygon& p) noexcept
    {
        return Cast<b2Polygon>(p);
    }

    [[nodiscard]] inline Polygon FromC(const b2Polygon& p) noexcept
    {
        return Cast<Polygon>(p);
    }

    [[nodiscard]] inline b2MassData ToC(const MassData& m) noexcept
    {
        return { m.mass, ToC(m.center), m.rotationalInertia };
    }

    [[nodiscard]] inline MassData FromC(const b2MassData& m) noexcept
    {
        return { m.mass, FromC(m.center), m.rotationalInertia };
    }

    [[nodiscard]] inline b2MotionLocks ToC(const MotionLocks& l) noexcept
    {
        return { l.linearX, l.linearY, l.angularZ };
    }

    [[nodiscard]] inline MotionLocks FromC(const b2MotionLocks& l) noexcept
    {
        return { l.linearX, l.linearY, l.angularZ };
    }

    [[nodiscard]] inline b2SurfaceMaterial ToC(const SurfaceMaterial& m) noexcept
    {
        b2SurfaceMaterial out = b2DefaultSurfaceMaterial();
        out.friction = m.friction;
        out.restitution = m.restitution;
        out.rollingResistance = m.rollingResistance;
        out.tangentSpeed = m.tangentSpeed;
        out.userMaterialId = m.userMaterialId;
        out.customColor = m.customColor;
        return out;
    }

    [[nodiscard]] inline SurfaceMaterial FromC(const b2SurfaceMaterial& m) noexcept
    {
        return { m.friction, m.restitution, m.rollingResistance, m.tangentSpeed, m.userMaterialId, m.customColor };
    }

    [[nodiscard]] inline b2BodyDef ToC(const BodyDef& def) noexcept
    {
        b2BodyDef out = b2DefaultBodyDef();
        out.type = static_cast<b2BodyType>(def.type);
        out.position = ToC(def.position);
        out.rotation = ToC(def.rotation);
        out.linearVelocity = ToC(def.linearVelocity);
        out.angularVelocity = def.angularVelocity;
        out.linearDamping = def.linearDamping;
        out.angularDamping = def.angularDamping;
        out.gravityScale = def.gravityScale;
        out.sleepThreshold = def.sleepThreshold;
        out.safetyFactor = def.safetyFactor;
        out.name = def.name;
        out.userData = def.userData;
        out.motionLocks = ToC(def.motionLocks);
        out.enableSleep = def.enableSleep;
        out.isAwake = def.isAwake;
        out.isBullet = def.isBullet;
        out.isEnabled = def.isEnabled;
        out.allowFastRotation = def.allowFastRotation;
        out.enableContactRecycling = def.enableContactRecycling;
        return out;
    }

    [[nodiscard]] inline BodyDef FromC(const b2BodyDef& def) noexcept
    {
        BodyDef out;
        out.type = static_cast<BodyType>(def.type);
        out.position = FromC(def.position);
        out.rotation = FromC(def.rotation);
        out.linearVelocity = FromC(def.linearVelocity);
        out.angularVelocity = def.angularVelocity;
        out.linearDamping = def.linearDamping;
        out.angularDamping = def.angularDamping;
        out.gravityScale = def.gravityScale;
        out.sleepThreshold = def.sleepThreshold;
        out.safetyFactor = def.safetyFactor;
        out.name = def.name;
        out.userData = def.userData;
        out.motionLocks = FromC(def.motionLocks);
        out.enableSleep = def.enableSleep;
        out.isAwake = def.isAwake;
        out.isBullet = def.isBullet;
        out.isEnabled = def.isEnabled;
        out.allowFastRotation = def.allowFastRotation;
        out.enableContactRecycling = def.enableContactRecycling;
        return out;
    }

    [[nodiscard]] inline b2ShapeDef ToC(const ShapeDef& def) noexcept
    {
        b2ShapeDef out = b2DefaultShapeDef();
        out.userData = def.userData;
        out.material = ToC(def.material);
        out.density = def.density;
        out.filter = ToC(def.filter);
        out.enableCustomFiltering = def.enableCustomFiltering;
        out.isSensor = def.isSensor;
        out.enableSensorEvents = def.enableSensorEvents;
        out.enableContactEvents = def.enableContactEvents;
        out.enableHitEvents = def.enableHitEvents;
        out.enablePreSolveEvents = def.enablePreSolveEvents;
        out.invokeContactCreation = def.invokeContactCreation;
        out.updateBodyMass = def.updateBodyMass;
        return out;
    }

    [[nodiscard]] inline ShapeDef FromC(const b2ShapeDef& def) noexcept
    {
        ShapeDef out;
        out.userData = def.userData;
        out.material = FromC(def.material);
        out.density = def.density;
        out.filter = FromC(def.filter);
        out.enableCustomFiltering = def.enableCustomFiltering;
        out.isSensor = def.isSensor;
        out.enableSensorEvents = def.enableSensorEvents;
        out.enableContactEvents = def.enableContactEvents;
        out.enableHitEvents = def.enableHitEvents;
        out.enablePreSolveEvents = def.enablePreSolveEvents;
        out.invokeContactCreation = def.invokeContactCreation;
        out.updateBodyMass = def.updateBodyMass;
        return out;
    }

    [[nodiscard]] inline b2Capacity ToC(const Capacity& c) noexcept
    {
        return { c.staticShapeCount, c.dynamicShapeCount, c.staticBodyCount,
                 c.dynamicBodyCount, c.contactCount,      c.arenaByteCount };
    }

    [[nodiscard]] inline Capacity FromC(const b2Capacity& c) noexcept
    {
        return { c.staticShapeCount, c.dynamicShapeCount, c.staticBodyCount,
                 c.dynamicBodyCount, c.contactCount,      c.arenaByteCount };
    }

    [[nodiscard]] inline WorldDef FromC(const b2WorldDef& def) noexcept
    {
        WorldDef out;
        out.gravity = FromC(def.gravity);
        out.restitutionThreshold = def.restitutionThreshold;
        out.restitutionIterations = def.restitutionIterations;
        out.enableRestitutionPropagation = def.enableRestitutionPropagation;
        out.hitEventThreshold = def.hitEventThreshold;
        out.contactHertz = def.contactHertz;
        out.contactDampingRatio = def.contactDampingRatio;
        out.contactSpeed = def.contactSpeed;
        out.maximumLinearSpeed = def.maximumLinearSpeed;
        out.enableSleep = def.enableSleep;
        out.enableContinuous = def.enableContinuous;
        out.workerCount = def.workerCount < 1 ? 1 : def.workerCount;
        out.userData = def.userData;
        out.capacity = FromC(def.capacity);
        return out;
    }

    [[nodiscard]] inline bool IsValidFloat(float v) noexcept
    {
        return b2IsValidFloat(v);
    }

    [[nodiscard]] inline bool IsValidVec2(Vec2 v) noexcept
    {
        return b2IsValidVec2(ToC(v));
    }

    [[nodiscard]] inline bool IsValid(const WorldDef& def) noexcept
    {
        return IsValidVec2(def.gravity) && IsValidFloat(def.restitutionThreshold) && def.restitutionIterations >= 0 &&
               IsValidFloat(def.hitEventThreshold) && IsValidFloat(def.contactHertz) &&
               IsValidFloat(def.contactDampingRatio) && IsValidFloat(def.contactSpeed) &&
               IsValidFloat(def.maximumLinearSpeed) && def.maximumLinearSpeed > 0.0f;
    }

    [[nodiscard]] inline bool IsValid(const BodyDef& def) noexcept
    {
        return IsValidVec2(def.position) && b2IsValidRot(ToC(def.rotation)) && IsValidVec2(def.linearVelocity) &&
               IsValidFloat(def.angularVelocity) && IsValidFloat(def.linearDamping) && def.linearDamping >= 0.0f &&
               IsValidFloat(def.angularDamping) && def.angularDamping >= 0.0f && IsValidFloat(def.sleepThreshold) &&
               def.sleepThreshold >= 0.0f && IsValidFloat(def.safetyFactor) && def.safetyFactor >= 0.0f &&
               IsValidFloat(def.gravityScale);
    }

    [[nodiscard]] inline bool IsValid(const SurfaceMaterial& m) noexcept
    {
        return IsValidFloat(m.friction) && m.friction >= 0.0f && IsValidFloat(m.restitution) && m.restitution >= 0.0f &&
               IsValidFloat(m.rollingResistance) && m.rollingResistance >= 0.0f && IsValidFloat(m.tangentSpeed);
    }

    [[nodiscard]] inline bool IsValid(const ShapeDef& def) noexcept
    {
        return IsValidFloat(def.density) && def.density >= 0.0f && IsValid(def.material);
    }

    [[nodiscard]] inline bool IsValid(const Circle& c) noexcept
    {
        return IsValidVec2(c.center) && IsValidFloat(c.radius) && c.radius >= 0.0f;
    }

    [[nodiscard]] inline bool IsLongEnough(Vec2 a, Vec2 b) noexcept
    {
        const float slop = 0.005f * b2GetLengthUnitsPerMeter();
        return DistanceSquared(a, b) > slop * slop;
    }

    [[nodiscard]] inline bool IsValid(const Capsule& c) noexcept
    {
        return IsValidVec2(c.center1) && IsValidVec2(c.center2) && IsValidFloat(c.radius) && c.radius >= 0.0f &&
               IsLongEnough(c.center1, c.center2);
    }

    [[nodiscard]] inline bool IsValid(const Segment& s) noexcept
    {
        return IsValidVec2(s.point1) && IsValidVec2(s.point2) && IsLongEnough(s.point1, s.point2);
    }

    [[nodiscard]] inline bool IsValid(const Polygon& p) noexcept
    {
        if (p.GetCount() < 1 || p.GetCount() > MaxPolygonVertices || !IsValidFloat(p.GetRadius()) ||
            p.GetRadius() < 0.0f || !IsValidVec2(p.GetCentroid()))
        {
            return false;
        }

        for (const Vec2 v : p.GetVertices())
        {
            if (!IsValidVec2(v))
            {
                return false;
            }
        }

        for (const Vec2 n : p.GetNormals())
        {
            if (!IsValidVec2(n))
            {
                return false;
            }
        }

        return true;
    }
} // namespace jade::b2d::detail
