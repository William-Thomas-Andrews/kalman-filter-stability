// Minimal test runner (no external framework). Return nonzero on failure.
#include "utils/queue.hpp"
#include "utils/ring_buffer.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <deque>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace {

int failures = 0;

void report(const char* test, bool ok, const std::string& why = "") {
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", test);
    if (!ok) {
        std::printf("      %s\n", why.c_str());
        failures++;
    }
    std::fflush(stdout); // keep earlier results visible if a later test crashes
}

// ---------------------------------------------------------------------------
// RingBuffer: single-threaded FIFO checks. Each test makes the same pushes on
// a RingBuffer<int> and a std::deque<int>, then checks that the pops match.
// Values are pushed as 1, 2, 3, ... so the k-th pop should return k.
// ---------------------------------------------------------------------------

using Buffer = utils::RingBuffer<int>;
using Reference = std::deque<int>;

// Push 'count' consecutive values, starting at 'next', into both containers.
void pushRange(Buffer& rb, Reference& expected, int& next, int count) {
    for (int i = 0; i < count; i++) {
        int value = next++; // push_back takes T&, so it needs an lvalue
        rb.push_back(value);
        expected.push_back(value);
    }
}

// Pop 'count' items from both containers and compare them.
// On a mismatch, fills 'why' and returns false.
bool popsMatch(Buffer& rb, Reference& expected, size_t count, std::string& why) {
    for (size_t i = 0; i < count; i++) {
        if (rb.empty()) {
            why = "empty() is true but " + std::to_string(expected.size()) + " item(s) should still be queued";
            return false;
        }
        const int want = expected.front();
        expected.pop_front();
        const int got = rb.pop_front();
        if (got != want) {
            why = "pop #" + std::to_string(want) + " returned " + std::to_string(got) +
                  " (expected " + std::to_string(want) + ")";
            return false;
        }
    }
    return true;
}

// Pop everything that should be left, then check the buffer reports empty.
bool drainMatches(Buffer& rb, Reference& expected, std::string& why) {
    if (!popsMatch(rb, expected, expected.size(), why)) {
        return false;
    }
    if (!rb.empty()) {
        why = "empty() is false after every pushed item was popped";
        return false;
    }
    return true;
}

void testNewBufferIsEmpty() {
    Buffer rb;
    report("RingBuffer: new buffer is empty", rb.empty(), "empty() is false on a new buffer");
}

void testFifoOrder() {
    Buffer rb;
    Reference expected;
    int next = 1;
    pushRange(rb, expected, next, 3);
    std::string why;
    const bool ok = drainMatches(rb, expected, why);
    report("RingBuffer: push 1,2,3 then pop all -> 1,2,3", ok, why);
}

void testExpand() {
    // Storage starts at 100 slots, so 250 pushes forces expand() more than once.
    Buffer rb;
    Reference expected;
    int next = 1;
    pushRange(rb, expected, next, 250);
    std::string why;
    const bool ok = drainMatches(rb, expected, why);
    report("RingBuffer: push 250 (forces expand), pop all in order", ok, why);
}

void testWrapAround() {
    // Push 7 / pop 5, 100 times: front and back wrap past the end of storage
    // several times, and expand() runs while the contents straddle the end.
    Buffer rb;
    Reference expected;
    int next = 1;
    std::string why;
    bool ok = true;
    for (int round = 0; ok && round < 100; round++) {
        pushRange(rb, expected, next, 7);
        ok = popsMatch(rb, expected, 5, why);
    }
    ok = ok && drainMatches(rb, expected, why);
    report("RingBuffer: push 7 / pop 5 x100 (wraps + expands), then drain", ok, why);
}

// ---------------------------------------------------------------------------
// Queue: shutdown behaviour. Experiment needs every reading pushed before
// signalShutdown() to reach the consumer, and the consumer to stop afterwards
// instead of blocking forever. Like Experiment::consumer() and try_pop(), these
// tests read wait_and_pop's result as "true = value holds an item".
// ---------------------------------------------------------------------------

using IntQueue = utils::Queue<int>;

// An exception escaping a std::thread calls std::terminate and kills the whole
// test run, so thread bodies in these tests run through guarded(), which
// records the first exception instead.
struct ThreadErrors {
    std::mutex lock;
    std::string first;
};

template <typename F>
auto guarded(std::shared_ptr<ThreadErrors> errors, F body) {
    return [errors, body] {
        try {
            body();
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lk(errors->lock);
            if (errors->first.empty()) {
                errors->first = e.what();
            }
        }
    };
}

// Call after the threads are joined: turns a recorded exception into a failure.
bool noThreadThrew(const ThreadErrors& errors, std::string& why) {
    if (errors.first.empty()) {
        return true;
    }
    why = "a thread threw: " + errors.first;
    return false;
}

// Runs 'body' on its own thread and waits up to 'timeout' for it to finish.
// If it doesn't (a thread is probably blocked forever), the thread is detached
// so the remaining tests still run. Because of that, 'body' must own what it
// uses through shared_ptr captures, not references to locals.
bool finishesWithin(std::chrono::milliseconds timeout, std::function<void()> body, std::string& why) {
    auto done = std::make_shared<std::promise<void>>();
    std::future<void> finished = done->get_future();
    std::thread worker([done, body = std::move(body)] {
        try {
            body();
            done->set_value();
        } catch (...) {
            done->set_exception(std::current_exception());
        }
    });
    if (finished.wait_for(timeout) == std::future_status::timeout) {
        worker.detach();
        why = "did not finish within " + std::to_string(timeout.count()) + " ms (a thread is blocked or stuck in a loop)";
        return false;
    }
    worker.join();
    try {
        finished.get();
    } catch (const std::exception& e) {
        why = std::string("threw: ") + e.what();
        return false;
    }
    return true;
}

// Check that 'received' is exactly 1, 2, ..., n.
bool receivedAllInOrder(const std::vector<int>& received, int n, std::string& why) {
    if (static_cast<int>(received.size()) > n) {
        why = "wait_and_pop returned true more times than items were pushed (" + std::to_string(n) +
              "); it should return false once the queue is empty and shut down";
        return false;
    }
    if (static_cast<int>(received.size()) != n) {
        why = "consumer received " + std::to_string(received.size()) + " of " + std::to_string(n) + " items";
        if (!received.empty()) {
            why += " (last one received: " + std::to_string(received.back()) + ")";
        }
        return false;
    }
    for (int i = 0; i < n; i++) {
        if (received[i] != i + 1) {
            why = "item #" + std::to_string(i + 1) + " was " + std::to_string(received[i]) +
                  " (out of order or duplicated)";
            return false;
        }
    }
    return true;
}

void testQueuePopReturnsTrue() {
    // A fresh queue with one item: wait_and_pop must hand it back and return true.
    // The queue is built in memory pre-filled with 0xFF bytes, so if a member
    // initializer (like 'shutdown = false') is ever lost, the member starts out
    // non-zero every time instead of whatever happened to be in that memory.
    alignas(IntQueue) unsigned char storage[sizeof(IntQueue)];
    std::memset(storage, 0xFF, sizeof(storage));
    IntQueue* q = new (storage) IntQueue;

    int in = 42;
    int out = 0;
    q->push(in);
    const bool popped = q->wait_and_pop(out);
    q->~IntQueue();

    std::string why;
    if (!popped) {
        why = "wait_and_pop returned false although it handed back an item (out = " + std::to_string(out) +
              ") and signalShutdown() was never called";
    } else if (out != 42) {
        why = "popped " + std::to_string(out) + ", expected 42";
    }
    report("Queue: wait_and_pop hands back a pushed item and returns true", popped && out == 42, why);
}

void testQueueDrainsAfterShutdown() {
    // Everything pushed before signalShutdown() must still come out; only after
    // the queue is empty should wait_and_pop return false.
    constexpr int kItems = 500;
    auto q = std::make_shared<IntQueue>();
    auto received = std::make_shared<std::vector<int>>();
    for (int i = 1; i <= kItems; i++) {
        int value = i;
        q->push(value);
    }
    q->signalShutdown();

    std::string why;
    bool ok = finishesWithin(1000ms, [q, received] {
        int value = 0;
        // Stops one past kItems, so a wait_and_pop that never returns false
        // fails the test instead of looping forever.
        while (received->size() <= kItems && q->wait_and_pop(value)) {
            received->push_back(value);
        }
    }, why);
    ok = ok && receivedAllInOrder(*received, kItems, why);
    report("Queue: items pushed before signalShutdown() still come out, then false", ok, why);
}

void testQueueShutdownWakesWaitingConsumer() {
    // A consumer already waiting on an empty queue must wake up and get false
    // when signalShutdown() is called, even though nothing else is ever pushed.
    auto q = std::make_shared<IntQueue>();
    auto result = std::make_shared<std::atomic<int>>(-1); // -1 = still waiting, 1 = true, 0 = false
    auto errors = std::make_shared<ThreadErrors>();

    std::string why;
    bool ok = finishesWithin(1000ms, [q, result, errors] {
        std::thread consumer(guarded(errors, [q, result] {
            int value = 0;
            *result = q->wait_and_pop(value) ? 1 : 0;
        }));
        std::this_thread::sleep_for(50ms); // give the consumer time to start waiting
        q->signalShutdown();
        consumer.join();
    }, why);
    ok = ok && noThreadThrew(*errors, why);
    if (ok && result->load() != 0) {
        ok = false;
        why = "wait_and_pop returned true after signalShutdown() on an empty queue";
    }
    report("Queue: signalShutdown() wakes a consumer waiting on an empty queue", ok, why);
}

void testQueueManyProducers() {
    // Same shape as Experiment: producers take the next value from a shared
    // counter and push it under one lock, and whoever pushes the last value
    // calls signalShutdown(). The consumer must get every value once, in order.
    constexpr int kProducers = 8;
    constexpr int kItems = 20000;
    struct Shared {
        IntQueue queue;
        std::mutex counterLock;
        int nextValue = 1;
        std::vector<int> received;
    };
    auto s = std::make_shared<Shared>();
    auto errors = std::make_shared<ThreadErrors>();

    std::string why;
    bool ok = finishesWithin(5000ms, [s, errors] {
        std::thread consumer(guarded(errors, [s] {
            int value = 0;
            // Stops one past kItems, so a wait_and_pop that never returns
            // false fails the test instead of looping forever.
            while (s->received.size() <= kItems && s->queue.wait_and_pop(value)) {
                s->received.push_back(value);
            }
        }));
        std::vector<std::thread> producers;
        for (int p = 0; p < kProducers; p++) {
            producers.emplace_back(guarded(errors, [s] {
                while (true) {
                    std::lock_guard<std::mutex> lk(s->counterLock);
                    if (s->nextValue > kItems) {
                        return;
                    }
                    int value = s->nextValue++;
                    s->queue.push(value);
                    if (value == kItems) {
                        s->queue.signalShutdown();
                        return;
                    }
                }
            }));
        }
        for (auto& t : producers) {
            t.join();
        }
        consumer.join();
    }, why);
    ok = ok && noThreadThrew(*errors, why);
    ok = ok && receivedAllInOrder(s->received, kItems, why);
    report("Queue: 8 producers, 1 consumer: every item arrives once, in order", ok, why);
}

} // namespace

int main() {
    testNewBufferIsEmpty();
    testFifoOrder();
    testExpand();
    testWrapAround();

    testQueuePopReturnsTrue();
    testQueueDrainsAfterShutdown();
    testQueueShutdownWakesWaitingConsumer();
    testQueueManyProducers();

    std::printf("%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
