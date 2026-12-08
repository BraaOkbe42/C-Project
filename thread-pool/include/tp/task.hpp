#pragma once

#include <cstddef>
#include <memory>
#include <new>
#include <type_traits>
#include <utility>

namespace tp {

// A move-only, type-erased `void()` callable (like C++23's
// std::move_only_function<void()>).
//
// std::function requires copyable callables, so it cannot hold a
// std::packaged_task. Task stores small callables inline (small-buffer
// optimization) and falls back to the heap for large ones. Type erasure is
// done with a static table of function pointers per stored type.
class Task {
public:
    Task() noexcept = default;

    template <typename F>
        requires(!std::is_same_v<std::decay_t<F>, Task> && std::is_invocable_v<std::decay_t<F>&>)
    Task(F&& f) {  // NOLINT(google-explicit-constructor): implicit like std::function
        using Fn = std::decay_t<F>;
        if constexpr (fits_inline<Fn>()) {
            ::new (static_cast<void*>(buffer_)) Fn(std::forward<F>(f));
            vtable_ = inline_vtable<Fn>();
        } else {
            heap_ = new Fn(std::forward<F>(f));
            vtable_ = heap_vtable<Fn>();
        }
    }

    Task(Task&& other) noexcept { move_from(other); }

    Task& operator=(Task&& other) noexcept {
        if (this != &other) {
            reset();
            move_from(other);
        }
        return *this;
    }

    Task(const Task&) = delete;
    Task& operator=(const Task&) = delete;

    ~Task() { reset(); }

    void operator()() { vtable_->invoke(*this); }

    explicit operator bool() const noexcept { return vtable_ != nullptr; }

private:
    static constexpr std::size_t kBufferSize = 48;

    struct VTable {
        void (*invoke)(Task&);
        void (*move)(Task& from, Task& to) noexcept;
        void (*destroy)(Task&) noexcept;
    };

    template <typename Fn>
    static constexpr bool fits_inline() {
        return sizeof(Fn) <= kBufferSize && alignof(Fn) <= alignof(std::max_align_t) &&
               std::is_nothrow_move_constructible_v<Fn>;
    }

    template <typename Fn>
    Fn* inline_ptr() noexcept {
        return std::launder(reinterpret_cast<Fn*>(buffer_));
    }

    // Function bodies are compiled once the class is complete, so the tables
    // can refer to the private members below.
    template <typename Fn>
    static const VTable* inline_vtable() noexcept {
        static constexpr VTable table{
            [](Task& t) { (*t.inline_ptr<Fn>())(); },
            [](Task& from, Task& to) noexcept {
                ::new (static_cast<void*>(to.buffer_)) Fn(std::move(*from.inline_ptr<Fn>()));
                std::destroy_at(from.inline_ptr<Fn>());
            },
            [](Task& t) noexcept { std::destroy_at(t.inline_ptr<Fn>()); },
        };
        return &table;
    }

    template <typename Fn>
    static const VTable* heap_vtable() noexcept {
        static constexpr VTable table{
            [](Task& t) { (*static_cast<Fn*>(t.heap_))(); },
            [](Task& from, Task& to) noexcept { to.heap_ = std::exchange(from.heap_, nullptr); },
            [](Task& t) noexcept { delete static_cast<Fn*>(t.heap_); },
        };
        return &table;
    }

    void move_from(Task& other) noexcept {
        if (other.vtable_ != nullptr) {
            other.vtable_->move(other, *this);
            vtable_ = std::exchange(other.vtable_, nullptr);
        }
    }

    void reset() noexcept {
        if (vtable_ != nullptr) {
            vtable_->destroy(*this);
            vtable_ = nullptr;
        }
    }

    const VTable* vtable_ = nullptr;
    union {
        alignas(std::max_align_t) unsigned char buffer_[kBufferSize];
        void* heap_;
    };
};

}  // namespace tp
