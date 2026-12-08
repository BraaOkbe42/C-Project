#pragma once

#include <algorithm>
#include <cstddef>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <new>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace ds {

// A dynamic array with the same growth and exception-safety guarantees as
// std::vector. Storage is raw memory from ::operator new; elements are built
// with placement new and destroyed explicitly, so capacity and size are
// managed separately.
template <typename T>
class Vector {
public:
    using value_type = T;
    using size_type = std::size_t;
    using difference_type = std::ptrdiff_t;
    using reference = T&;
    using const_reference = const T&;
    using pointer = T*;
    using const_pointer = const T*;
    using iterator = T*;
    using const_iterator = const T*;
    using reverse_iterator = std::reverse_iterator<iterator>;
    using const_reverse_iterator = std::reverse_iterator<const_iterator>;

    Vector() noexcept = default;

    explicit Vector(size_type count) : Vector() {
        reserve(count);
        std::uninitialized_value_construct_n(data_, count);
        size_ = count;
    }

    Vector(size_type count, const T& value) : Vector() {
        reserve(count);
        std::uninitialized_fill_n(data_, count, value);
        size_ = count;
    }

    Vector(std::initializer_list<T> init) : Vector() {
        reserve(init.size());
        std::uninitialized_copy(init.begin(), init.end(), data_);
        size_ = init.size();
    }

    template <std::input_iterator It>
    Vector(It first, It last) : Vector() {
        for (; first != last; ++first) {
            emplace_back(*first);
        }
    }

    Vector(const Vector& other) : Vector() {
        reserve(other.size_);
        std::uninitialized_copy(other.begin(), other.end(), data_);
        size_ = other.size_;
    }

    Vector(Vector&& other) noexcept
        : data_(std::exchange(other.data_, nullptr)),
          size_(std::exchange(other.size_, 0)),
          capacity_(std::exchange(other.capacity_, 0)) {}

    // Copy-and-swap: strong exception guarantee for assignment.
    Vector& operator=(const Vector& other) {
        if (this != &other) {
            Vector copy(other);
            swap(copy);
        }
        return *this;
    }

    Vector& operator=(Vector&& other) noexcept {
        if (this != &other) {
            Vector moved(std::move(other));
            swap(moved);
        }
        return *this;
    }

    ~Vector() {
        destroy_all();
        deallocate(data_);
    }

    // Element access
    reference operator[](size_type pos) noexcept { return data_[pos]; }
    const_reference operator[](size_type pos) const noexcept { return data_[pos]; }

    reference at(size_type pos) {
        if (pos >= size_) {
            throw std::out_of_range("ds::Vector::at: index out of range");
        }
        return data_[pos];
    }
    const_reference at(size_type pos) const {
        if (pos >= size_) {
            throw std::out_of_range("ds::Vector::at: index out of range");
        }
        return data_[pos];
    }

    reference front() noexcept { return data_[0]; }
    const_reference front() const noexcept { return data_[0]; }
    reference back() noexcept { return data_[size_ - 1]; }
    const_reference back() const noexcept { return data_[size_ - 1]; }
    pointer data() noexcept { return data_; }
    const_pointer data() const noexcept { return data_; }

    // Iterators
    iterator begin() noexcept { return data_; }
    const_iterator begin() const noexcept { return data_; }
    const_iterator cbegin() const noexcept { return data_; }
    iterator end() noexcept { return data_ + size_; }
    const_iterator end() const noexcept { return data_ + size_; }
    const_iterator cend() const noexcept { return data_ + size_; }
    reverse_iterator rbegin() noexcept { return reverse_iterator(end()); }
    reverse_iterator rend() noexcept { return reverse_iterator(begin()); }
    const_reverse_iterator rbegin() const noexcept { return const_reverse_iterator(end()); }
    const_reverse_iterator rend() const noexcept { return const_reverse_iterator(begin()); }

    // Capacity
    [[nodiscard]] bool empty() const noexcept { return size_ == 0; }
    size_type size() const noexcept { return size_; }
    size_type capacity() const noexcept { return capacity_; }

    void reserve(size_type new_capacity) {
        if (new_capacity > capacity_) {
            reallocate(new_capacity);
        }
    }

    void shrink_to_fit() {
        if (capacity_ > size_) {
            reallocate(size_);
        }
    }

    // Modifiers
    void clear() noexcept {
        destroy_all();
        size_ = 0;
    }

    void push_back(const T& value) { emplace_back(value); }
    void push_back(T&& value) { emplace_back(std::move(value)); }

    template <typename... Args>
    reference emplace_back(Args&&... args) {
        if (size_ == capacity_) {
            // Build the new element first, in the new buffer, so that `args`
            // may safely refer to an element of this vector.
            const size_type new_capacity = grown_capacity();
            T* new_data = allocate(new_capacity);
            try {
                std::construct_at(new_data + size_, std::forward<Args>(args)...);
            } catch (...) {
                deallocate(new_data);
                throw;
            }
            try {
                relocate(data_, data_ + size_, new_data);
            } catch (...) {
                std::destroy_at(new_data + size_);
                deallocate(new_data);
                throw;
            }
            destroy_all();
            deallocate(data_);
            data_ = new_data;
            capacity_ = new_capacity;
        } else {
            std::construct_at(data_ + size_, std::forward<Args>(args)...);
        }
        return data_[size_++];
    }

    void pop_back() noexcept {
        --size_;
        std::destroy_at(data_ + size_);
    }

    template <typename... Args>
    iterator emplace(const_iterator pos, Args&&... args) {
        const auto index = static_cast<size_type>(pos - cbegin());
        if (index == size_) {
            emplace_back(std::forward<Args>(args)...);
            return begin() + index;
        }
        // Build a temporary first: `args` may alias an element we are about to move.
        T value(std::forward<Args>(args)...);
        emplace_back(std::move(back()));
        std::move_backward(begin() + index, end() - 2, end() - 1);
        data_[index] = std::move(value);
        return begin() + index;
    }

    iterator insert(const_iterator pos, const T& value) { return emplace(pos, value); }
    iterator insert(const_iterator pos, T&& value) { return emplace(pos, std::move(value)); }

    iterator erase(const_iterator pos) { return erase(pos, pos + 1); }

    iterator erase(const_iterator first, const_iterator last) {
        const auto index = static_cast<size_type>(first - cbegin());
        const auto count = static_cast<size_type>(last - first);
        if (count == 0) {
            return begin() + index;
        }
        std::move(begin() + index + count, end(), begin() + index);
        std::destroy(end() - count, end());
        size_ -= count;
        return begin() + index;
    }

    void resize(size_type count) {
        if (count < size_) {
            std::destroy(begin() + count, end());
        } else if (count > size_) {
            reserve(count);
            std::uninitialized_value_construct(data_ + size_, data_ + count);
        }
        size_ = count;
    }

    void resize(size_type count, const T& value) {
        if (count < size_) {
            std::destroy(begin() + count, end());
        } else if (count > size_) {
            if (count > capacity_) {
                Vector bigger;
                bigger.reserve(count);
                std::uninitialized_fill(bigger.data_ + size_, bigger.data_ + count, value);
                try {
                    relocate(data_, data_ + size_, bigger.data_);
                } catch (...) {
                    std::destroy(bigger.data_ + size_, bigger.data_ + count);
                    throw;
                }
                bigger.size_ = count;
                destroy_all();
                size_ = 0;
                swap(bigger);
                return;
            }
            std::uninitialized_fill(data_ + size_, data_ + count, value);
        }
        size_ = count;
    }

    void swap(Vector& other) noexcept {
        std::swap(data_, other.data_);
        std::swap(size_, other.size_);
        std::swap(capacity_, other.capacity_);
    }

    friend void swap(Vector& a, Vector& b) noexcept { a.swap(b); }

    friend bool operator==(const Vector& a, const Vector& b) {
        return std::equal(a.begin(), a.end(), b.begin(), b.end());
    }

    friend auto operator<=>(const Vector& a, const Vector& b)
        requires std::three_way_comparable<T>
    {
        return std::lexicographical_compare_three_way(a.begin(), a.end(), b.begin(), b.end());
    }

private:
    static T* allocate(size_type n) {
        if (n == 0) {
            return nullptr;
        }
        return static_cast<T*>(::operator new(n * sizeof(T), std::align_val_t{alignof(T)}));
    }

    static void deallocate(T* p) noexcept {
        if (p != nullptr) {
            ::operator delete(p, std::align_val_t{alignof(T)});
        }
    }

    // Move elements if moving cannot throw; otherwise copy, so that a failure
    // leaves the source untouched (strong exception guarantee).
    static void relocate(T* first, T* last, T* dest) {
        if constexpr (std::is_nothrow_move_constructible_v<T> || !std::is_copy_constructible_v<T>) {
            std::uninitialized_move(first, last, dest);
        } else {
            std::uninitialized_copy(first, last, dest);
        }
    }

    void reallocate(size_type new_capacity) {
        T* new_data = allocate(new_capacity);
        try {
            relocate(data_, data_ + size_, new_data);
        } catch (...) {
            deallocate(new_data);
            throw;
        }
        destroy_all();
        deallocate(data_);
        data_ = new_data;
        capacity_ = new_capacity;
    }

    size_type grown_capacity() const noexcept { return capacity_ == 0 ? 1 : capacity_ * 2; }

    void destroy_all() noexcept { std::destroy(data_, data_ + size_); }

    T* data_ = nullptr;
    size_type size_ = 0;
    size_type capacity_ = 0;
};

}  // namespace ds
