#pragma once

#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Transform.hpp"
#include "jade/b2d/Vec2.hpp"

#include <span>

namespace jade::b2d
{
    // Two shapes started touching
    struct ContactBeginTouchEvent
    {
        ShapeId shapeIdA{};
        ShapeId shapeIdB{};
        // Transient, check validity before use
        ContactId contactId{};
    };

    // Two shapes stopped touching, the shapes and contact may already be destroyed
    struct ContactEndTouchEvent
    {
        ShapeId shapeIdA{};
        ShapeId shapeIdB{};
        ContactId contactId{};
    };

    // Two shapes hit faster than the world hit threshold
    struct ContactHitEvent
    {
        ShapeId shapeIdA{};
        ShapeId shapeIdB{};
        ContactId contactId{};
        // Midpoint between the two surfaces, may be speculative
        Vec2 point{};
        // From shape A to shape B
        Vec2 normal{};
        // Always positive
        float approachSpeed{ 0.0f };
    };

    // A shape started overlapping a sensor shape
    struct SensorBeginTouchEvent
    {
        ShapeId sensorShapeId{};
        ShapeId visitorShapeId{};
    };

    // A shape stopped overlapping a sensor shape, either may already be destroyed
    struct SensorEndTouchEvent
    {
        ShapeId sensorShapeId{};
        ShapeId visitorShapeId{};
    };

    // A body moved during the step
    struct BodyMoveEvent
    {
        void* userData{ nullptr };
        Transform transform{};
        BodyId bodyId{};
        // Went to sleep this step
        bool fellAsleep{ false };
    };

    // A joint went over its force or torque threshold
    struct JointEvent
    {
        JointId jointId{};
        void* userData{ nullptr };
    };

    // The spans below point into world memory, valid until the next Step or world change
    struct ContactEvents
    {
        std::span<const ContactBeginTouchEvent> begin{};
        std::span<const ContactEndTouchEvent> end{};
        std::span<const ContactHitEvent> hit{};
    };

    struct SensorEvents
    {
        std::span<const SensorBeginTouchEvent> begin{};
        std::span<const SensorEndTouchEvent> end{};
    };

    struct BodyEvents
    {
        std::span<const BodyMoveEvent> move{};
    };

    // Only awake joints with a threshold set below their force or torque report
    struct JointEvents
    {
        std::span<const JointEvent> events{};
    };
} // namespace jade::b2d
