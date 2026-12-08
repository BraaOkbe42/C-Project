#pragma once

#include <stdexcept>

namespace test {

// Counts live instances so tests can prove that every constructed object is
// destroyed exactly once. Copies can be made to throw on demand. The move
// constructor is deliberately not noexcept.
struct Tracked {
    int value = 0;

    explicit Tracked(int v) : value(v) { ++alive_; }

    Tracked(const Tracked& other) : value(other.value) {
        ++copies_;
        if (throw_on_copy_ != 0 && copies_ == throw_on_copy_) {
            throw std::runtime_error("copy failed");
        }
        ++alive_;
    }

    Tracked(Tracked&& other) noexcept(false) : value(other.value) { ++alive_; }

    Tracked& operator=(const Tracked&) = default;
    Tracked& operator=(Tracked&&) = default;

    ~Tracked() { --alive_; }

    friend bool operator==(const Tracked& a, const Tracked& b) { return a.value == b.value; }

    static void reset() {
        alive_ = 0;
        copies_ = 0;
        throw_on_copy_ = 0;
    }
    static int alive() { return alive_; }
    static void throw_on_copy_number(int n) {
        copies_ = 0;
        throw_on_copy_ = n;
    }

private:
    static inline int alive_ = 0;
    static inline int copies_ = 0;
    static inline int throw_on_copy_ = 0;
};

}  // namespace test
