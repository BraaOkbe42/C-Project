#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>

#include "ds/vector.hpp"
#include "tracked.hpp"

using ds::Vector;
using test::Tracked;

TEST(Vector, StartsEmpty) {
    Vector<int> v;
    EXPECT_TRUE(v.empty());
    EXPECT_EQ(v.size(), 0u);
    EXPECT_EQ(v.capacity(), 0u);
    EXPECT_EQ(v.begin(), v.end());
}

TEST(Vector, PushBackGrowsGeometrically) {
    Vector<int> v;
    for (int i = 0; i < 1000; ++i) {
        v.push_back(i);
    }
    ASSERT_EQ(v.size(), 1000u);
    EXPECT_GE(v.capacity(), 1000u);
    EXPECT_LT(v.capacity(), 2048u + 1);
    for (int i = 0; i < 1000; ++i) {
        EXPECT_EQ(v[static_cast<std::size_t>(i)], i);
    }
}

TEST(Vector, InitializerListAndComparison) {
    Vector<int> a{1, 2, 3};
    Vector<int> b{1, 2, 3};
    Vector<int> c{1, 2, 4};
    EXPECT_EQ(a, b);
    EXPECT_NE(a, c);
    EXPECT_LT(a, c);
}

TEST(Vector, AtThrowsOutOfRange) {
    Vector<int> v{1, 2};
    EXPECT_EQ(v.at(1), 2);
    EXPECT_THROW(v.at(2), std::out_of_range);
}

TEST(Vector, CopyIsDeepAndMoveSteals) {
    Vector<std::string> a{"one", "two"};
    Vector<std::string> copy = a;
    copy[0] = "changed";
    EXPECT_EQ(a[0], "one");

    const auto* old_data = a.data();
    Vector<std::string> moved = std::move(a);
    EXPECT_EQ(moved.data(), old_data);
    EXPECT_TRUE(a.empty());  // NOLINT(bugprone-use-after-move): moved-from state is specified
}

TEST(Vector, SupportsMoveOnlyTypes) {
    Vector<std::unique_ptr<int>> v;
    for (int i = 0; i < 20; ++i) {
        v.push_back(std::make_unique<int>(i));
    }
    EXPECT_EQ(*v[19], 19);
    v.erase(v.begin());
    EXPECT_EQ(*v.front(), 1);
}

TEST(Vector, EmplaceBackOfOwnElementSurvivesReallocation) {
    Vector<std::string> v{"a long string that is not stored inline"};
    ASSERT_EQ(v.size(), v.capacity());  // next push reallocates
    v.push_back(v[0]);
    EXPECT_EQ(v[1], v[0]);
}

TEST(Vector, InsertAndEraseInMiddle) {
    Vector<int> v{1, 2, 4, 5};
    auto it = v.insert(v.begin() + 2, 3);
    EXPECT_EQ(*it, 3);
    EXPECT_EQ(v, (Vector<int>{1, 2, 3, 4, 5}));

    it = v.erase(v.begin() + 1, v.begin() + 3);
    EXPECT_EQ(*it, 4);
    EXPECT_EQ(v, (Vector<int>{1, 4, 5}));
}

TEST(Vector, ResizeAndShrink) {
    Vector<int> v;
    v.resize(5, 7);
    EXPECT_EQ(v, (Vector<int>{7, 7, 7, 7, 7}));
    v.resize(2);
    EXPECT_EQ(v.size(), 2u);
    v.shrink_to_fit();
    EXPECT_EQ(v.capacity(), 2u);
}

TEST(Vector, EveryConstructedElementIsDestroyed) {
    Tracked::reset();
    {
        Vector<Tracked> v;
        for (int i = 0; i < 100; ++i) {
            v.emplace_back(i);
        }
        v.erase(v.begin() + 10, v.begin() + 20);
        Vector<Tracked> copy = v;
        copy.erase(copy.begin() + 5, copy.end());
        v.clear();
    }
    EXPECT_EQ(Tracked::alive(), 0);
}

TEST(Vector, StrongGuaranteeWhenCopyThrowsDuringGrowth) {
    Tracked::reset();
    {
        Vector<Tracked> v;
        v.reserve(4);
        for (int i = 0; i < 4; ++i) {
            v.emplace_back(i);
        }
        // Tracked's move constructor may throw, so the vector must copy on
        // reallocation. Make the third copy fail.
        Tracked::throw_on_copy_number(3);
        EXPECT_THROW(v.emplace_back(99), std::runtime_error);
        Tracked::throw_on_copy_number(0);

        ASSERT_EQ(v.size(), 4u);
        for (int i = 0; i < 4; ++i) {
            EXPECT_EQ(v[static_cast<std::size_t>(i)].value, i);
        }
    }
    EXPECT_EQ(Tracked::alive(), 0);
}
