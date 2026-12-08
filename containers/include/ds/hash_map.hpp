#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <memory>
#include <new>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace ds {

// Open-addressing hash map with linear probing.
//
// - Capacity is always a power of two, so the bucket index is a mask instead
//   of a modulo.
// - Erased slots become tombstones, so probe chains stay intact; tombstones
//   count toward the load factor and are dropped on the next rehash.
// - Elements live in raw slot storage and are built with placement new.
template <typename Key, typename Value, typename Hash = std::hash<Key>,
          typename KeyEqual = std::equal_to<Key>>
class HashMap {
public:
    using key_type = Key;
    using mapped_type = Value;
    using value_type = std::pair<const Key, Value>;
    using size_type = std::size_t;

private:
    enum class State : std::uint8_t { Empty, Full, Tombstone };

    struct Slot {
        State state = State::Empty;
        alignas(value_type) unsigned char storage[sizeof(value_type)];

        value_type* get() noexcept { return std::launder(reinterpret_cast<value_type*>(storage)); }
        const value_type* get() const noexcept {
            return std::launder(reinterpret_cast<const value_type*>(storage));
        }
    };

    template <bool IsConst>
    class Iter {
        using SlotPtr = std::conditional_t<IsConst, const Slot*, Slot*>;

    public:
        using iterator_category = std::forward_iterator_tag;
        using value_type = HashMap::value_type;
        using difference_type = std::ptrdiff_t;
        using reference = std::conditional_t<IsConst, const value_type&, value_type&>;
        using pointer = std::conditional_t<IsConst, const value_type*, value_type*>;

        Iter() = default;
        Iter(SlotPtr slot, SlotPtr end) : slot_(slot), end_(end) { skip_to_full(); }

        // Allow iterator -> const_iterator. A template, so it is never
        // mistaken for the copy constructor of Iter<false>.
        template <bool OtherConst>
            requires(IsConst && !OtherConst)
        Iter(const Iter<OtherConst>& other) : slot_(other.slot_), end_(other.end_) {}

        reference operator*() const { return *slot_->get(); }
        pointer operator->() const { return slot_->get(); }

        Iter& operator++() {
            ++slot_;
            skip_to_full();
            return *this;
        }
        Iter operator++(int) {
            Iter copy = *this;
            ++*this;
            return copy;
        }

        friend bool operator==(const Iter& a, const Iter& b) { return a.slot_ == b.slot_; }

    private:
        friend class HashMap;
        template <bool>
        friend class Iter;

        void skip_to_full() {
            while (slot_ != end_ && slot_->state != State::Full) {
                ++slot_;
            }
        }

        SlotPtr slot_ = nullptr;
        SlotPtr end_ = nullptr;
    };

public:
    using iterator = Iter<false>;
    using const_iterator = Iter<true>;

    static constexpr double kMaxLoadFactor = 0.75;

    HashMap() = default;

    explicit HashMap(size_type expected_elements) { reserve(expected_elements); }

    HashMap(std::initializer_list<value_type> init) {
        reserve(init.size());
        for (const auto& kv : init) {
            insert(kv);
        }
    }

    HashMap(const HashMap& other) : hash_(other.hash_), equal_(other.equal_) {
        reserve(other.size_);
        for (const auto& kv : other) {
            insert(kv);
        }
    }

    HashMap(HashMap&& other) noexcept
        : slots_(std::move(other.slots_)),
          capacity_(std::exchange(other.capacity_, 0)),
          size_(std::exchange(other.size_, 0)),
          tombstones_(std::exchange(other.tombstones_, 0)),
          hash_(std::move(other.hash_)),
          equal_(std::move(other.equal_)) {}

    HashMap& operator=(const HashMap& other) {
        if (this != &other) {
            HashMap copy(other);
            swap(copy);
        }
        return *this;
    }

    HashMap& operator=(HashMap&& other) noexcept {
        if (this != &other) {
            HashMap moved(std::move(other));
            swap(moved);
        }
        return *this;
    }

    ~HashMap() { destroy_all(); }

    // Iterators
    iterator begin() noexcept { return iterator(slots_.get(), slots_.get() + capacity_); }
    iterator end() noexcept { return iterator(slots_.get() + capacity_, slots_.get() + capacity_); }
    const_iterator begin() const noexcept {
        return const_iterator(slots_.get(), slots_.get() + capacity_);
    }
    const_iterator end() const noexcept {
        return const_iterator(slots_.get() + capacity_, slots_.get() + capacity_);
    }

    // Capacity
    [[nodiscard]] bool empty() const noexcept { return size_ == 0; }
    size_type size() const noexcept { return size_; }
    size_type bucket_count() const noexcept { return capacity_; }
    double load_factor() const noexcept {
        return capacity_ == 0 ? 0.0 : static_cast<double>(size_) / static_cast<double>(capacity_);
    }

    void reserve(size_type expected_elements) {
        const size_type needed = capacity_for(expected_elements);
        if (needed > capacity_) {
            rehash(needed);
        }
    }

    // Lookup
    iterator find(const Key& key) {
        const size_type index = find_index(key);
        return index == npos ? end() : make_iterator(index);
    }
    const_iterator find(const Key& key) const {
        const size_type index = find_index(key);
        return index == npos ? end()
                             : const_iterator(slots_.get() + index, slots_.get() + capacity_);
    }
    bool contains(const Key& key) const { return find_index(key) != npos; }

    Value& at(const Key& key) {
        const size_type index = find_index(key);
        if (index == npos) {
            throw std::out_of_range("ds::HashMap::at: key not found");
        }
        return slots_[index].get()->second;
    }
    const Value& at(const Key& key) const {
        const size_type index = find_index(key);
        if (index == npos) {
            throw std::out_of_range("ds::HashMap::at: key not found");
        }
        return slots_[index].get()->second;
    }

    Value& operator[](const Key& key) { return try_emplace(key).first->second; }
    Value& operator[](Key&& key) { return try_emplace(std::move(key)).first->second; }

    // Modifiers
    std::pair<iterator, bool> insert(const value_type& kv) { return try_emplace(kv.first, kv.second); }
    std::pair<iterator, bool> insert(value_type&& kv) {
        return try_emplace(std::move(const_cast<Key&>(kv.first)), std::move(kv.second));
    }

    template <typename K, typename... Args>
    std::pair<iterator, bool> try_emplace(K&& key, Args&&... args) {
        grow_if_needed();
        const std::size_t h = mixed_hash(key);
        size_type index = h & mask();
        size_type first_tombstone = npos;
        while (true) {
            Slot& slot = slots_[index];
            if (slot.state == State::Empty) {
                break;
            }
            if (slot.state == State::Tombstone) {
                if (first_tombstone == npos) {
                    first_tombstone = index;
                }
            } else if (equal_(slot.get()->first, key)) {
                return {make_iterator(index), false};
            }
            index = (index + 1) & mask();
        }
        // Reuse the first tombstone on the probe path to keep chains short.
        const size_type target = first_tombstone != npos ? first_tombstone : index;
        Slot& slot = slots_[target];
        std::construct_at(slot.get(), std::piecewise_construct,
                          std::forward_as_tuple(std::forward<K>(key)),
                          std::forward_as_tuple(std::forward<Args>(args)...));
        if (slot.state == State::Tombstone) {
            --tombstones_;
        }
        slot.state = State::Full;
        ++size_;
        return {make_iterator(target), true};
    }

    template <typename K, typename V>
    std::pair<iterator, bool> insert_or_assign(K&& key, V&& value) {
        auto [it, inserted] = try_emplace(std::forward<K>(key), std::forward<V>(value));
        if (!inserted) {
            it->second = std::forward<V>(value);
        }
        return {it, inserted};
    }

    size_type erase(const Key& key) {
        const size_type index = find_index(key);
        if (index == npos) {
            return 0;
        }
        erase_at(index);
        return 1;
    }

    iterator erase(const_iterator pos) {
        const auto index = static_cast<size_type>(pos.slot_ - slots_.get());
        erase_at(index);
        return make_iterator(index + 1);
    }

    void clear() noexcept {
        destroy_all();
        for (size_type i = 0; i < capacity_; ++i) {
            slots_[i].state = State::Empty;
        }
        size_ = 0;
        tombstones_ = 0;
    }

    void swap(HashMap& other) noexcept {
        using std::swap;
        swap(slots_, other.slots_);
        swap(capacity_, other.capacity_);
        swap(size_, other.size_);
        swap(tombstones_, other.tombstones_);
        swap(hash_, other.hash_);
        swap(equal_, other.equal_);
    }

    friend bool operator==(const HashMap& a, const HashMap& b) {
        if (a.size() != b.size()) {
            return false;
        }
        for (const auto& [key, value] : a) {
            auto it = b.find(key);
            if (it == b.end() || !(it->second == value)) {
                return false;
            }
        }
        return true;
    }

private:
    static constexpr size_type npos = static_cast<size_type>(-1);
    static constexpr size_type kMinCapacity = 8;

    size_type mask() const noexcept { return capacity_ - 1; }

    // std::hash for integers is the identity on most standard libraries; with a
    // power-of-two table that would use only the low bits. A mixing step
    // spreads every input bit across the whole hash.
    template <typename K>
    std::size_t mixed_hash(const K& key) const {
        // splitmix64 finalizer
        auto h = static_cast<std::uint64_t>(hash_(key));
        h ^= h >> 30;
        h *= 0xBF58476D1CE4E5B9ULL;
        h ^= h >> 27;
        h *= 0x94D049BB133111EBULL;
        h ^= h >> 31;
        return static_cast<std::size_t>(h);
    }

    static size_type capacity_for(size_type elements) {
        const auto needed = static_cast<size_type>(static_cast<double>(elements) / kMaxLoadFactor) + 1;
        return std::bit_ceil(std::max(needed, kMinCapacity));
    }

    iterator make_iterator(size_type index) {
        return iterator(slots_.get() + index, slots_.get() + capacity_);
    }

    size_type find_index(const Key& key) const {
        if (capacity_ == 0) {
            return npos;
        }
        size_type index = mixed_hash(key) & mask();
        for (size_type probes = 0; probes < capacity_; ++probes) {
            const Slot& slot = slots_[index];
            if (slot.state == State::Empty) {
                return npos;
            }
            if (slot.state == State::Full && equal_(slot.get()->first, key)) {
                return index;
            }
            index = (index + 1) & mask();
        }
        return npos;
    }

    void erase_at(size_type index) {
        std::destroy_at(slots_[index].get());
        slots_[index].state = State::Tombstone;
        --size_;
        ++tombstones_;
    }

    void grow_if_needed() {
        if (capacity_ == 0) {
            rehash(kMinCapacity);
            return;
        }
        const auto used = static_cast<double>(size_ + tombstones_ + 1);
        if (used > kMaxLoadFactor * static_cast<double>(capacity_)) {
            // Many tombstones: rehash at the same size to clear them.
            // Otherwise the table is genuinely full: double it.
            const bool mostly_tombstones = tombstones_ > size_;
            rehash(mostly_tombstones ? capacity_ : capacity_ * 2);
        }
    }

    void rehash(size_type new_capacity) {
        auto new_slots = std::make_unique<Slot[]>(new_capacity);
        const size_type new_mask = new_capacity - 1;
        for (size_type i = 0; i < capacity_; ++i) {
            Slot& old_slot = slots_[i];
            if (old_slot.state != State::Full) {
                continue;
            }
            size_type index = mixed_hash(old_slot.get()->first) & new_mask;
            while (new_slots[index].state == State::Full) {
                index = (index + 1) & new_mask;
            }
            // Keys are const inside value_type; move the pair through a
            // const_cast, which is safe because the old slot is destroyed next.
            value_type* old_value = old_slot.get();
            std::construct_at(new_slots[index].get(), std::piecewise_construct,
                              std::forward_as_tuple(std::move(const_cast<Key&>(old_value->first))),
                              std::forward_as_tuple(std::move(old_value->second)));
            new_slots[index].state = State::Full;
            std::destroy_at(old_value);
            old_slot.state = State::Empty;
        }
        slots_ = std::move(new_slots);
        capacity_ = new_capacity;
        tombstones_ = 0;
    }

    void destroy_all() noexcept {
        if constexpr (!std::is_trivially_destructible_v<value_type>) {
            for (size_type i = 0; i < capacity_; ++i) {
                if (slots_[i].state == State::Full) {
                    std::destroy_at(slots_[i].get());
                }
            }
        }
    }

    std::unique_ptr<Slot[]> slots_;
    size_type capacity_ = 0;
    size_type size_ = 0;
    size_type tombstones_ = 0;
    [[no_unique_address]] Hash hash_{};
    [[no_unique_address]] KeyEqual equal_{};
};

}  // namespace ds
