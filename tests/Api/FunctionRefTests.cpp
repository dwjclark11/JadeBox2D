#include <jade/b2d/JadeBox2D.hpp>

#include <doctest/doctest.h>

using namespace jade::b2d;

namespace
{
    int Twice(int value)
    {
        return value * 2;
    }

    int CallWith(FunctionRef<int(int)> fn, int value)
    {
        return fn(value);
    }
} // namespace

TEST_CASE("FunctionRef calls lambdas")
{
    CHECK(CallWith([](int v) { return v + 1; }, 4) == 5);

    const auto addTen = [](int v) { return v + 10; };
    CHECK(CallWith(addTen, 1) == 11);
}

TEST_CASE("FunctionRef calls function pointers")
{
    CHECK(CallWith(&Twice, 21) == 42);
}

TEST_CASE("FunctionRef keeps state of the referenced callable")
{
    int total = 0;
    auto accumulate = [&total](int v)
    {
        total += v;
        return total;
    };

    FunctionRef<int(int)> ref{ accumulate };
    CHECK(ref(3) == 3);
    CHECK(ref(4) == 7);
    CHECK(total == 7);

    FunctionRef<int(int)> copy{ ref };
    CHECK(copy(1) == 8);
}

TEST_CASE("FunctionRef supports void and reference arguments")
{
    int seen = 0;
    auto store = [&seen](const int& v) { seen = v; };

    FunctionRef<void(const int&)> ref{ store };
    ref(9);
    CHECK(seen == 9);
}

TEST_CASE("FunctionRef converts the return type")
{
    auto halfInt = [](int v) { return v / 2; };
    FunctionRef<float(int)> ref{ halfInt };
    CHECK(ref(7) == 3.0f);
}
