# Containers

Header-only containers written from scratch, to show what the standard library does under the hood.

## ds::Vector&lt;T&gt;

A dynamic array with the same interface and guarantees as `std::vector`.

- **Raw storage.** Memory comes from `::operator new` and elements are built with placement new (`std::construct_at`) and destroyed explicitly, so capacity and size are separate.
- **Growth.** Capacity doubles, so `push_back` is amortized O(1).
- **Strong exception guarantee.** When growing, elements are moved only if their move constructor is `noexcept`; otherwise they are copied, so a throwing copy leaves the vector unchanged. A test checks this with a type whose copy throws on demand.
- **Aliasing.** `v.push_back(v[0])` works even when it reallocates: the new element is built before the old buffer is released.
- **Rule of five.** Copy and move constructors and assignments; assignment uses copy-and-swap.
- Iterators, `insert`, `erase`, `resize`, `reserve`, `shrink_to_fit` and comparison operators (`<=>`).

## ds::HashMap&lt;K, V&gt;

An open-addressing hash map with linear probing.

- **Cache-friendly.** All entries live in one array, unlike `std::unordered_map`, which allocates a node per element. In `containers_benchmark` (1 million random keys: insert, find, erase) it runs about 3 times faster than `std::unordered_map`.
- **Power-of-two capacity.** The bucket index is a bit mask instead of a modulo. Because `std::hash<int>` is the identity, hashes are mixed first (splitmix64) so the high bits matter too.
- **Tombstones.** Erasing marks the slot as deleted so probe chains stay intact. Tombstones count toward the 0.75 load factor; a table that fills up with them is rehashed at the same size instead of doubling.
- `operator[]`, `try_emplace`, `insert_or_assign`, `erase` while iterating, copy and move.
- A differential test runs 50,000 random operations against `std::map` and compares the results after each one.

## ds::SpscRingBuffer&lt;T, N&gt;

A lock-free queue for exactly one producer thread and one consumer thread, as used between a sensor driver and a processing thread.

- No locks: the producer writes only `tail_`, the consumer only `head_`, both `std::atomic`.
- **Memory ordering.** The producer builds the element, then publishes it with a `release` store; the consumer reads the index with `acquire`, so it sees the finished element.
- **No false sharing.** `head_` and `tail_` sit on separate 64-byte cache lines, and each side caches the other's index to avoid reading the shared line on every call.
- Indices grow without wrapping and are masked on access, so "full" and "empty" are told apart without wasting a slot.
- A stress test passes one million values between two threads and checks order and sum; CI runs it under ThreadSanitizer.

## Leak checking

Every test that stores objects uses a `Tracked` type that counts live instances, and checks that the count returns to zero.
