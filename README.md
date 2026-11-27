# JadeBox2D

A modern C++23 wrapper for [Box2D 3.2](https://github.com/erincatto/box2d), built for game engines.

- Namespace `jade::b2d`, MIT licensed.
- Typed, RAII based API over the Box2D 3 C API.
- Same simulation results as raw Box2D, proven by parity tests that compare world state hashes.
- No Box2D headers in the public headers, so your engine code never sees the C API.

## Why

Box2D 3 is fast and well designed, but its C API is easy to misuse from C++:

- Manual create and destroy calls, with ids that nothing cleans up for you.
- `b2_` enums, plain structs with easy-to-forget `b2Default*Def()` calls.
- Bad input usually means an assert in debug and undefined behavior in release.
- Callbacks take a `void*` context.

JadeBox2D keeps the Box2D 3 model (id handles, polled events, soft step solver) and adds:

- **Ownership when you want it:** `Body`, `Shape`, `Joint`, `Chain` and `World` destroy themselves. `BodyRef`, `ShapeRef` and friends are cheap non-owning views.
- **Errors instead of aborts:** creation returns `std::expected`, and invalid definitions are rejected before they reach Box2D.
- **Safe setters:** invalid values are ignored instead of tripping an assert.
- **C++ callbacks:** lambdas for queries, filters and pre-solve, with no `void*` plumbing.
- **Designated-initializer friendly defs:** `BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, 4.0f } }`.

## Features

- World, bodies, shapes (circle, capsule, segment, polygon), one-sided chains and chain segments.
- All nine Box2D 3.2 joint types, with local frames: distance, filter, motor, mover, pogo, prismatic, revolute, weld, wheel.
- Events: contact begin, end and hit, sensor, body move and joint events.
- Queries: ray casts, shape casts, AABB overlap, point and shape tests.
- Character mover: `CastMover`, `CollideMover`, `SolvePlanes`, `ClipVector`.
- Explosions, surface materials, sensors, filters, custom filter and pre-solve callbacks.
- Debug draw through a `DebugDraw` class you override.
- Contact data with manifold impulses, world tuning, profiling, memory stats.
- Your own job system through the `TaskSystem` interface.
- Can live in the same binary as Box2D 2.4.2, so engines can migrate gradually (tested).

## Quick start

```cpp
#include <jade/b2d/JadeBox2D.hpp>

#include <cstdio>
#include <utility>

using namespace jade::b2d;

int main()
{
    auto created = World::Create(WorldDef{ .gravity = Vec2{ 0.0f, -10.0f } });
    if (!created)
    {
        std::printf("world failed: %s\n", ToString(created.error()));
        return 1;
    }

    World world = std::move(*created);

    auto ground = world.CreateOwnedBody(BodyDef{ .type = BodyType::Static });
    auto box = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, 4.0f } });
    if (!ground || !box)
    {
        return 1;
    }

    if (!ground->CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(20.0f, 1.0f, Vec2{ 0.0f, -1.0f })) ||
        !box->CreateShape(ShapeDef{}, Polygon::MakeBox(0.5f, 0.5f)))
    {
        return 1;
    }

    for (int frame = 0; frame < 120; ++frame)
    {
        world.Step(1.0f / 60.0f);
    }

    const Vec2 position = box->GetPosition();
    std::printf("box rests at (%.2f, %.2f)\n", position.x, position.y);
    return 0;
}
```

- `World`, `Body` and the other owners are move-only and clean up on scope exit.
- Declare the `World` first so it is destroyed last.
- `CreateShape` and friends are `[[nodiscard]]`, so ignoring a failure is a compiler warning.

## Requirements

- CMake 3.25 or newer.
- A C++23 compiler with `std::expected` and `std::move_only_function`:
  - MSVC 17.9 (VS 2022 17.9) or newer.
  - GCC 13 or newer.
  - Clang with a standard library that has both (recent libc++, or a libstdc++ whose headers expose `std::expected` to your Clang version).
- A C compiler for Box2D itself (C17).
- Box2D 3.2.0 is downloaded by CMake. Git and network access are needed on the first configure.
- Single precision only.

## Build

Plain CMake:

```
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

With the included `CMakePresets.json`:

```
cmake --preset x64-debug
cmake --build --preset x64-debug
```

- Presets: `x64-debug`, `x64-release`, `x86-debug`, `x86-release`, `linux-debug`, `macos-debug`.
- Tests, examples and install rules are only enabled when JadeBox2D is the top-level project.

## Use it in your project

As a subdirectory:

```cmake
add_subdirectory(external/JadeBox2D)
target_link_libraries(my_game PRIVATE jade_b2d::jade_b2d)
```

With FetchContent:

```cmake
include(FetchContent)
FetchContent_Declare(jade_b2d
    GIT_REPOSITORY <your-repo-url>
    GIT_TAG <tag>
)
FetchContent_MakeAvailable(jade_b2d)
target_link_libraries(my_game PRIVATE jade_b2d::jade_b2d)
```

From an install:

```
cmake --install build --prefix <prefix>
```

```cmake
find_package(JadeBox2D REQUIRED)
target_link_libraries(my_game PRIVATE jade_b2d::jade_b2d)
```

- Linking `jade_b2d::jade_b2d` brings in C++23 and the include path, nothing else.
- Box2D is linked privately into the static library, its headers are never exposed.

## A tour of the API

Names below are the real ones. The snippets assume `world`, `ground` and `box` from the quick start.

### Errors

```cpp
auto shape = box->CreateShape(ShapeDef{}, Circle{ Vec2{}, -1.0f });
if (!shape)
{
    std::printf("rejected: %s\n", ToString(shape.error())); // InvalidGeometry
}
```

- `Error` is `InvalidDefinition`, `InvalidGeometry`, `InvalidHandle` or `CreationFailed`.
- Setters never abort. They ignore invalid values, or return `false` when they have something to report.

### Events

Events are polled after `Step`. The spans stay valid until the next step.

```cpp
world.Step(1.0f / 60.0f);

for (const ContactBeginTouchEvent& begin : world.GetContactEvents().begin)
{
    // begin.shapeIdA, begin.shapeIdB
}

for (const ContactHitEvent& hit : world.GetContactEvents().hit)
{
    if (const auto data = GetContactData(hit.contactId))
    {
        const float impulse = data->manifold.points[0].totalNormalImpulse;
        // damage, sound volume, ...
    }
}

for (const SensorBeginTouchEvent& touch : world.GetSensorEvents().begin)
{
    // touch.sensorShapeId, touch.visitorShapeId
}

for (const BodyMoveEvent& move : world.GetBodyEvents().move)
{
    // move.bodyId, move.transform, move.fellAsleep
}
```

- Turn events on per shape in `ShapeDef` (`enableContactEvents`, `enableHitEvents`, `enableSensorEvents`).
- Box2D 3 has no PostSolve callback. Read manifold impulses from hit events or `GetContacts()` after the step instead.

### Queries

```cpp
const RayResult ray = world.CastRayClosest(Vec2{ 0.0f, 10.0f }, Vec2{ 0.0f, -20.0f }, QueryFilter{});
if (ray.hit)
{
    // ray.shapeId, ray.point, ray.normal, ray.fraction
}

std::vector<ShapeId> found;
world.OverlapAABB(AABB{ Vec2{ -2.0f, 0.0f }, Vec2{ 2.0f, 2.0f } }, QueryFilter{},
                  [&](ShapeId id)
                  {
                      found.push_back(id);
                      return true; // keep going
                  });
```

- Query callbacks are `FunctionRef`, so they do not allocate and must not outlive the call.
- `CastRay` and `CastShape` callbacks return a fraction to clip, ignore or stop the cast.

### Joints

Joints use local frames on each body, so the anchor and the axis are one transform.

```cpp
auto pivot = world.CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 5.0f, 8.0f } });
auto bob = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 7.0f, 8.0f } });
if (pivot && bob && bob->CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.3f }))
{
    RevoluteJointDef def;
    def.base.bodyA = pivot->GetId();
    def.base.bodyB = bob->GetId();
    def.base.localFrameB.p = Vec2{ -2.0f, 0.0f }; // pivot is 2 m to the left of the bob

    if (auto joint = world.CreateOwnedJoint(def))
    {
        joint->EnableMotor(true);
        joint->SetTargetMotorSpeed(1.0f);
        joint->SetMaxMotorTorque(50.0f);
    }
}
```

- Typed refs (`RevoluteJointRef`, `PrismaticJointRef`, ...) expose the full 3.2 accessors.
- `JointRef::As<RevoluteJointRef>()` returns an empty optional when the type does not match.
- Joint creation and destruction are not allowed during `Step`.

### Chains

```cpp
const std::vector<Vec2> points{ Vec2{ 10.0f, 0.0f }, Vec2{ 5.0f, 1.0f }, Vec2{ 0.0f, 0.0f } };

ChainDef terrain;
terrain.points = points;
terrain.ghost1 = Vec2{ 11.0f, 0.0f };
terrain.ghost2 = Vec2{ -1.0f, 0.0f };

auto chain = ground->CreateOwnedChain(terrain);
```

- Chains are one-sided: they collide on the right of the point direction. List terrain from right to left, and solid loops counter-clockwise.
- Open chains need finite ghost points.

### Callbacks

```cpp
world.SetCustomFilterCallback([](ShapeId a, ShapeId b) { return true; });
```

- Set on the owning `World`, which keeps the callback alive.
- Custom filter, pre-solve and pre-continuous callbacks can run on worker threads during `Step`. Keep them thread safe, and do not touch the world from inside them.

### Character mover

```cpp
world.CollideMover(capsule, QueryFilter{},
                   [&](ShapeId, const PlaneResult& result)
                   {
                       if (result.hit)
                       {
                           planes.push_back(CollisionPlane{ .plane = result.plane });
                       }

                       return true;
                   });

const PlaneSolverResult solved = SolvePlanes(Vec2{ velocity.x * dt, velocity.y * dt }, planes);
position += solved.delta;
velocity = ClipVector(velocity, planes);
```

- See `examples/CharacterMover.cpp` for the whole loop, with gravity and a wall.

### Debug draw

```cpp
struct MyDraw final : DebugDraw
{
    void DrawSolidPolygon(const Transform& transform, std::span<const Vec2> vertices, float radius,
                          HexColor color) override
    {
        // forward to your renderer
    }

    void DrawLine(Vec2 a, Vec2 b, HexColor color) override
    {
    }
};

MyDraw draw;
world.Draw(draw, DebugDrawOptions{ .drawJoints = true, .drawContacts = true });
```

- Override only what you render, everything else is a no-op.
- Colors are `0xRRGGBB`. `ToRgb(color)` gives floats.

## Examples

Built with the project (`JADE_B2D_BUILD_EXAMPLES`) and run as part of the tests:

- `examples/HelloWorld.cpp`: a box falls onto the ground.
- `examples/CharacterMover.cpp`: a capsule character walks, falls and stops at a wall.
- `examples/DebugDrawText.cpp`: a debug draw class that counts what the world draws.

## CMake options

| Option | Default | Meaning |
| --- | --- | --- |
| `JADE_B2D_BUILD_TESTS` | top level only | Unit tests, parity tests and the API coverage check |
| `JADE_B2D_BUILD_EXAMPLES` | top level only | Examples in `examples/` |
| `JADE_B2D_INSTALL` | top level only | Install rules and package config |
| `JADE_B2D_WARNINGS_AS_ERRORS` | OFF | Warnings fail the build of the wrapper |
| `JADE_B2D_BOX2D_DISABLE_SIMD` | OFF | Build Box2D without SIMD |
| `JADE_B2D_BOX2D_VALIDATE` | ON | Box2D heavy validation, only active without `NDEBUG` |

## Testing

- Unit tests cover every public type and behavior, including bad input.
- Parity tests run the same scenes through raw Box2D and the wrapper and compare world state hashes, positions, events and draw calls.
- A coexistence test links the wrapper and Box2D 2.4.2 in one executable.

```
ctest --test-dir build --output-on-failure
```

## Threading and safety rules

- A world is not thread safe. Use it from one thread at a time.
- Do not create or destroy bodies, shapes, joints or chains during `Step` or inside a world callback. This cannot be detected, so it is documented instead.
- Event spans and contact ids are only valid until the next `Step`.
- Calling a method on a destroyed or null ref is not checked, same as Box2D. Use `IsValid()` when unsure.

## Project layout

```
include/jade/b2d/   public headers (JadeBox2D.hpp includes everything)
src/                implementation, the only place that includes Box2D headers
tests/              API tests, raw parity tests, coexistence test
examples/           small runnable programs
cmake/              Box2D fetch and package config
```

## Status

Implemented: everything listed under Features.

Not wrapped yet:
- Recording, replay and world snapshots.
- Standalone shape functions from `collision.h` (cast, collide, distance, time of impact).
- The standalone dynamic tree.

## License

JadeBox2D is released under the MIT license, see `LICENSE`.

## Third party

JadeBox2D builds on these projects, which CMake downloads at configure time and which are not copied into this repository:

- [Box2D](https://github.com/erincatto/box2d) 3.2.0, MIT, Copyright Erin Catto.
- [Box2D](https://github.com/erincatto/box2d) 2.4.2, MIT, Copyright Erin Catto. Only used by the coexistence test.
- [doctest](https://github.com/doctest/doctest), MIT, Copyright Viktor Kirilov. Only used by the tests

