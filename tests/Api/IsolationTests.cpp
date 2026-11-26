#include <jade/b2d/JadeBox2D.hpp>

#include <doctest/doctest.h>

#if defined(B2_API) || defined(B2_PI) || defined(B2_DEFAULT_CATEGORY_BITS) || defined(B2_MAX_POLYGON_VERTICES) ||      \
    defined(BOX2D_EXPORT)
#error "Box2D C headers leaked through the jade_b2d public headers"
#endif

TEST_CASE("Public headers do not expose Box2D C headers")
{
    CHECK(true);
}

TEST_CASE("Box2D version")
{
    const jade::b2d::Version version = jade::b2d::GetBox2DVersion();
    CHECK(version.major == 3);
    CHECK(version.minor == 2);
    CHECK(version.revision == 0);
}
