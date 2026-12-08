#include <gtest/gtest.h>

#include <map>
#include <memory>
#include <random>
#include <string>

#include "ds/hash_map.hpp"
#include "tracked.hpp"

using ds::HashMap;

TEST(HashMap, InsertFindErase) {
    HashMap<std::string, int> m;
    EXPECT_TRUE(m.insert({"a", 1}).second);
    EXPECT_FALSE(m.insert({"a", 2}).second);  // existing key is kept
    EXPECT_EQ(m.at("a"), 1);
    EXPECT_TRUE(m.contains("a"));
    EXPECT_EQ(m.erase("a"), 1u);
    EXPECT_FALSE(m.contains("a"));
    EXPECT_EQ(m.erase("a"), 0u);
    EXPECT_THROW(m.at("a"), std::out_of_range);
}

TEST(HashMap, SubscriptDefaultConstructs) {
    HashMap<std::string, int> m;
    m["x"] += 5;
    m["x"] += 5;
    EXPECT_EQ(m["x"], 10);
    EXPECT_EQ(m.size(), 1u);
}

TEST(HashMap, LoadFactorStaysBounded) {
    HashMap<int, int> m;
    for (int i = 0; i < 10'000; ++i) {
        m[i] = i;
        EXPECT_LE(m.load_factor(), (HashMap<int, int>::kMaxLoadFactor));
    }
    EXPECT_EQ(m.size(), 10'000u);
    EXPECT_EQ(m.bucket_count() & (m.bucket_count() - 1), 0u);  // power of two
}

TEST(HashMap, TombstonesDoNotBreakProbeChains) {
    HashMap<int, int> m;
    for (int i = 0; i < 100; ++i) {
        m[i] = i;
    }
    for (int i = 0; i < 100; i += 2) {
        m.erase(i);
    }
    for (int i = 1; i < 100; i += 2) {
        ASSERT_TRUE(m.contains(i)) << i;
    }
    // Churn: repeated insert/erase must not grow the table without bound.
    const auto buckets = m.bucket_count();
    for (int round = 0; round < 100; ++round) {
        m[1000 + round] = round;
        m.erase(1000 + round);
    }
    EXPECT_LE(m.bucket_count(), buckets * 2);
}

TEST(HashMap, IteratesOverEveryElementOnce) {
    HashMap<int, int> m{{1, 10}, {2, 20}, {3, 30}};
    int key_sum = 0;
    int value_sum = 0;
    for (const auto& [k, v] : m) {
        key_sum += k;
        value_sum += v;
    }
    EXPECT_EQ(key_sum, 6);
    EXPECT_EQ(value_sum, 60);
}

TEST(HashMap, EraseWhileIterating) {
    HashMap<int, int> m;
    for (int i = 0; i < 50; ++i) {
        m[i] = i;
    }
    for (auto it = m.begin(); it != m.end();) {
        if (it->first % 3 == 0) {
            it = m.erase(it);
        } else {
            ++it;
        }
    }
    EXPECT_EQ(m.size(), 33u);
}

TEST(HashMap, CopyAndMove) {
    HashMap<std::string, std::string> a{{"k", "v"}};
    HashMap<std::string, std::string> b = a;
    b["k"] = "changed";
    EXPECT_EQ(a["k"], "v");

    HashMap<std::string, std::string> c = std::move(a);
    EXPECT_EQ(c["k"], "v");
    EXPECT_TRUE(a.empty());  // NOLINT(bugprone-use-after-move)
}

TEST(HashMap, MoveOnlyValues) {
    HashMap<int, std::unique_ptr<int>> m;
    for (int i = 0; i < 100; ++i) {
        m.try_emplace(i, std::make_unique<int>(i * i));
    }
    EXPECT_EQ(*m.at(9), 81);
}

TEST(HashMap, NoLeaksThroughRehashAndErase) {
    test::Tracked::reset();
    {
        HashMap<int, test::Tracked> m;
        for (int i = 0; i < 500; ++i) {
            m.try_emplace(i, i);
        }
        for (int i = 0; i < 500; i += 3) {
            m.erase(i);
        }
        HashMap<int, test::Tracked> copy = m;
        m.clear();
    }
    EXPECT_EQ(test::Tracked::alive(), 0);
}

// Differential test: random operations must match std::map exactly.
TEST(HashMap, MatchesStdMapUnderRandomOperations) {
    std::mt19937 rng(42);
    std::uniform_int_distribution<int> key_dist(0, 500);
    std::uniform_int_distribution<int> op_dist(0, 2);

    HashMap<int, int> ours;
    std::map<int, int> reference;
    for (int step = 0; step < 50'000; ++step) {
        const int key = key_dist(rng);
        switch (op_dist(rng)) {
            case 0:
                ours[key] = step;
                reference[key] = step;
                break;
            case 1:
                ASSERT_EQ(ours.erase(key), reference.erase(key));
                break;
            default:
                ASSERT_EQ(ours.contains(key), reference.contains(key));
                break;
        }
        ASSERT_EQ(ours.size(), reference.size());
    }
    for (const auto& [k, v] : reference) {
        ASSERT_EQ(ours.at(k), v);
    }
}
