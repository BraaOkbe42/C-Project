# Thread Pool, Scheduler and Task Graph

Three layers of concurrency built on `std::thread`, `std::mutex` and `std::condition_variable`.

## ThreadPool

```cpp
tp::ThreadPool pool(4);
auto answer = pool.submit([](int a, int b) { return a * b; }, 6, 7);
auto urgent = pool.submit(tp::Priority::High, [] { return load_map(); });
answer.get();   // 42; rethrows if the job threw
```

- `submit()` wraps the job in a `std::packaged_task` and returns its `std::future`, so return values and exceptions reach the caller.
- Arguments are captured by value when the job is submitted, because the job may run after the caller's stack frame is gone.
- One shared queue (a `std::priority_queue`) orders jobs by priority, then FIFO by sequence number.
- Workers sleep on a condition variable while the queue is empty.
- RAII: the destructor finishes every queued job and joins all workers, so no thread outlives the pool. `wait_idle()` blocks until all work is done.

## Task: type erasure

`std::function` needs a copyable callable, and a `std::packaged_task` is move-only. `tp::Task` is a small move-only function wrapper (like C++23 `std::move_only_function`):

- Callables up to 48 bytes are stored inside the object (small-buffer optimization). Larger ones go to the heap.
- Each stored type gets a static table of function pointers (invoke, move, destroy). That is the "vtable" of type erasure, without inheritance.

## Scheduler

```cpp
tp::Scheduler scheduler(pool);
scheduler.schedule_after(500ms, [] { ... });
auto heartbeat = scheduler.schedule_every(100ms, [] { ... });
heartbeat.cancel();
```

A single timer thread waits with `condition_variable::wait_until` for the earliest deadline, then hands the job to the pool, so a slow job never delays the timer. Adding a timer earlier than all others wakes the thread. Periodic jobs run at a fixed rate from their first deadline, so they do not drift.

## TaskGraph

```cpp
tp::TaskGraph graph;
auto compile_a = graph.add("compile a", [] { ... });
auto compile_b = graph.add("compile b", [] { ... });
auto link      = graph.add("link",      [] { ... });
graph.depends_on(link, compile_a);
graph.depends_on(link, compile_b);
graph.run(pool);   // a and b in parallel, then link
```

- Before running, Kahn's algorithm checks the graph and reports a cycle with a node on it.
- Each node keeps a counter of unfinished dependencies; the job that brings it to zero submits the node.
- If a job throws, its direct and indirect dependents are skipped, independent branches still run, and `run()` rethrows the first exception.

`examples/build_pipeline.cpp` runs a build-and-test pipeline with this graph: 8 steps that would take 860 ms one after another finish in about 300 ms on 4 threads.

## Tests

Futures and exceptions, priority order, draining on shutdown, many producers at once, timer order and cancellation, graph order, parallelism, cycle detection and failure propagation. CI also runs them under ThreadSanitizer.
