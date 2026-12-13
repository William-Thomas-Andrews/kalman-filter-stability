// Minimal test runner (no external framework). Return nonzero on failure.
#include "kf/cholesky.hpp"
#include "utils/queue.hpp"
#include "utils/ring_buffer.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <new>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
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

// ---------------------------------------------------------------------------
// Cholesky: for a symmetric positive-definite A, kf::cholesky(A) must return a
// lower-triangular L with A = L L^T. For anything else it must return an error
// value: not throw, not hang, and not hand back an unusable L. Only 2x2 and
// 4x4 are tested because those are the square shapes matrix.cpp instantiates.
// ---------------------------------------------------------------------------

template <typename T, int8_t n>
using Square = kf::Matrix<T, n, n>;

std::string num(double v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.9g", v);
    return buf;
}

// Unit roundoff u = 2^-p for a p-bit significand (implicit bit included).
template <typename T>
constexpr double unitRoundoff() {
    if constexpr (std::is_same_v<T, kf::float16_t>) {
        return 0x1p-11;
    } else if constexpr (std::is_same_v<T, kf::float32_t>) {
        return 0x1p-24;
    } else {
        return 0x1p-53;
    }
}

// gamma_k = k u / (1 - k u): bounds the relative error of k rounded operations.
constexpr double roundingGamma(int k, double u) {
    return k * u / (1.0 - k * u);
}

// Row-major values computed in double, rounded to T.
template <typename T, int8_t n>
Square<T, n> makeMatrix(const std::vector<double>& rowMajor) {
    std::vector<T> values;
    values.reserve(rowMajor.size());
    for (double v : rowMajor) {
        values.push_back(static_cast<T>(v));
    }
    return Square<T, n>(values);
}

template <typename T, int8_t n>
double entry(const Square<T, n>& A, int i, int j) {
    return static_cast<double>(A[static_cast<int8_t>(i), static_cast<int8_t>(j)]);
}

// B B^T for an n x n row-major B, computed in double (exact for small integers).
std::vector<double> timesOwnTranspose(const std::vector<double>& B, int n) {
    std::vector<double> A(static_cast<size_t>(n * n), 0.0);
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            for (int k = 0; k < n; k++) {
                A[i * n + j] += B[i * n + k] * B[j * n + k];
            }
        }
    }
    return A;
}

// Factors whose every intermediate value is a small integer.
const std::vector<double> kExactL2 = {2, 0,
                                      1, 3};
const std::vector<double> kExactL4 = {2, 0, 0, 0,
                                      1, 3, 0, 0,
                                     -1, 2, 1, 0,
                                      0, 1, -2, 2};

enum class CholeskyOutcome { Factored, Rejected, Threw, TimedOut };

template <typename T, int8_t n>
struct CholeskyRun {
    CholeskyOutcome outcome = CholeskyOutcome::TimedOut;
    Square<T, n> L;
    std::string detail; // error text, exception text, or timeout note
};

// Turns whatever error type cholesky returns into text for failure messages.
template <typename E>
std::string errorText(const E& e) {
    if constexpr (std::is_convertible_v<const E&, std::string>) {
        return std::string(e);
    } else if constexpr (requires(std::ostream& os) { os << e; }) {
        std::ostringstream os;
        os << e;
        return os.str();
    } else {
        return "(error value with no text)";
    }
}

// Runs kf::cholesky on its own thread with a time limit, so a hang or an
// exception shows up as a failed test instead of stopping the whole run.
template <typename T, int8_t n>
CholeskyRun<T, n> runCholesky(const Square<T, n>& A) {
    auto input = std::make_shared<Square<T, n>>(A);
    auto run = std::make_shared<CholeskyRun<T, n>>();
    std::string why;
    const bool finished = finishesWithin(500ms, [input, run] {
        auto result = kf::cholesky(*input);
        if (result) {
            run->L = result.value();
            run->outcome = CholeskyOutcome::Factored;
        } else {
            run->detail = errorText(result.error());
            run->outcome = CholeskyOutcome::Rejected;
        }
    }, why);
    if (!finished) {
        // A timed-out thread may still write to `run`, so report from a fresh object.
        CholeskyRun<T, n> failed;
        failed.outcome = why.starts_with("threw") ? CholeskyOutcome::Threw : CholeskyOutcome::TimedOut;
        failed.detail = why;
        return failed;
    }
    return *run;
}

template <typename T, int8_t n>
std::string outcomeText(const CholeskyRun<T, n>& run) {
    switch (run.outcome) {
        case CholeskyOutcome::Factored: {
            std::ostringstream os;
            os << "returned L = " << run.L;
            return os.str();
        }
        case CholeskyOutcome::Rejected:
            return "returned an error: " + run.detail;
        case CholeskyOutcome::Threw:    // detail reads "threw: <message>"
        case CholeskyOutcome::TimedOut: // detail reads "did not finish within ..."
            return run.detail;
    }
    return run.detail;
}

// Checks that L is a usable Cholesky factor of A: finite, lower-triangular,
// positive diagonal, and A - L L^T within the backward-error bound for T
// (Higham, "Accuracy and Stability of Numerical Algorithms", Thm 10.3):
//   |A - L L^T|_ij <= gamma_{n+1} (|L||L^T|)_ij <= gamma_{n+1} / (1 - gamma_{n+1}) * sqrt(a_ii a_jj)
// plus gamma_n in double for this check's own computation of L L^T.
template <typename T, int8_t n>
bool isValidFactor(const Square<T, n>& A, const Square<T, n>& L, std::string& why) {
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            const double lij = entry(L, i, j);
            const std::string at = "L[" + std::to_string(i) + "," + std::to_string(j) + "] = " + num(lij);
            if (!std::isfinite(lij)) {
                why = at + ", which is not finite";
                return false;
            }
            if (j > i && lij != 0.0) {
                why = at + ", but L must be lower-triangular";
                return false;
            }
            if (j == i && !(lij > 0.0)) {
                why = at + ", but the diagonal must be positive";
                return false;
            }
        }
    }
    const double g = roundingGamma(n + 1, unitRoundoff<T>());
    const double bound = g / (1.0 - g) + roundingGamma(n, unitRoundoff<double>());
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            double llt = 0.0;
            for (int k = 0; k < n; k++) {
                llt += entry(L, i, k) * entry(L, j, k);
            }
            const double a = entry(A, i, j);
            const double allowed = bound * std::sqrt(entry(A, i, i) * entry(A, j, j));
            if (std::abs(a - llt) > allowed) {
                const std::string ij = "[" + std::to_string(i) + "," + std::to_string(j) + "]";
                why = "(L L^T)" + ij + " = " + num(llt) + " but A" + ij + " = " + num(a) + ": off by " +
                      num(std::abs(a - llt)) + ", the rounding bound for " + kf::precisionName<T>() +
                      " allows " + num(allowed);
                return false;
            }
        }
    }
    return true;
}

template <typename T>
std::string choleskyLabel(const std::string& what) {
    return std::string("Cholesky<") + kf::precisionName<T>() + ">: " + what;
}

std::string sizeName(int n) {
    return std::to_string(n) + "x" + std::to_string(n);
}

// Every intermediate value is a small integer, so correctly rounded
// + - * / sqrt (which IEEE 754 guarantees) must reproduce L exactly.
template <typename T, int8_t n>
void testCholeskyExact(const std::vector<double>& expectedL) {
    const auto run = runCholesky<T, n>(makeMatrix<T, n>(timesOwnTranspose(expectedL, n)));
    std::string why;
    bool ok = run.outcome == CholeskyOutcome::Factored;
    if (!ok) {
        why = "cholesky " + outcomeText(run);
    }
    for (int i = 0; ok && i < n; i++) {
        for (int j = 0; ok && j < n; j++) {
            if (entry(run.L, i, j) != expectedL[i * n + j]) {
                ok = false;
                why = "L[" + std::to_string(i) + "," + std::to_string(j) + "] = " + num(entry(run.L, i, j)) +
                      ", expected exactly " + num(expectedL[i * n + j]) + " (differs by " +
                      num(entry(run.L, i, j) - expectedL[i * n + j]) + ")";
            }
        }
    }
    report(choleskyLabel<T>("integer " + sizeName(n) + " factors exactly").c_str(), ok, why);
}

// Random well-conditioned SPD matrices: A = B B^T + n I, B uniform in [-1, 1].
template <typename T, int8_t n>
void testCholeskyRandomSpd() {
    constexpr int kMatrices = 50;
    std::mt19937 gen(12345);
    // mt19937's raw output is the same on every platform; uniform_real_distribution's is not.
    auto uniform = [&gen] { return static_cast<double>(gen()) / 4294967296.0 * 2.0 - 1.0; };

    std::string why;
    bool ok = true;
    for (int m = 0; ok && m < kMatrices; m++) {
        std::vector<double> B(static_cast<size_t>(n * n));
        for (double& b : B) {
            b = uniform();
        }
        std::vector<double> values = timesOwnTranspose(B, n);
        for (int i = 0; i < n; i++) {
            values[i * n + i] += n;
        }
        const auto A = makeMatrix<T, n>(values);
        const auto run = runCholesky<T, n>(A);
        if (run.outcome != CholeskyOutcome::Factored) {
            ok = false;
            why = "matrix #" + std::to_string(m) + ": cholesky " + outcomeText(run);
        } else if (!isValidFactor(A, run.L, why)) {
            ok = false;
            why = "matrix #" + std::to_string(m) + ": " + why;
        }
    }
    report(choleskyLabel<T>(std::to_string(kMatrices) + " random SPD " + sizeName(n) +
                            ": A = L L^T within the rounding bound").c_str(), ok, why);
}

// Appends a failure line to `why` unless cholesky returns an error value.
template <typename T, int8_t n>
bool rejects(const std::string& name, const std::vector<double>& values, std::string& why) {
    const auto run = runCholesky<T, n>(makeMatrix<T, n>(values));
    if (run.outcome == CholeskyOutcome::Rejected) {
        return true;
    }
    why += (why.empty() ? "" : "\n      ") + name + ": cholesky " + outcomeText(run);
    return false;
}

// Not positive definite: every case must come back as an error value.
template <typename T>
void testCholeskyRejects() {
    std::vector<double> thirdPivotNegative = timesOwnTranspose(kExactL4, 4);
    thirdPivotNegative[2 * 4 + 2] = 4; // third pivot becomes 4 - 1 - 4 = -1
    std::vector<double> lastPivotNegative = timesOwnTranspose(kExactL4, 4);
    lastPivotNegative[3 * 4 + 3] = 4;  // last pivot becomes 4 - 0 - 1 - 4 = -1

    std::string why;
    bool ok = true;
    ok &= rejects<T, 2>("[[-1,0],[0,1]] (first pivot negative)", {-1, 0, 0, 1}, why);
    ok &= rejects<T, 2>("zero matrix", {0, 0, 0, 0}, why);
    ok &= rejects<T, 2>("[[1,1],[1,1]] (singular: second pivot exactly 0)", {1, 1, 1, 1}, why);
    ok &= rejects<T, 4>("4x4 with third pivot -1", thirdPivotNegative, why);
    ok &= rejects<T, 4>("4x4 with last pivot -1", lastPivotNegative, why);
    report(choleskyLabel<T>("non-positive-definite input returns an error").c_str(), ok, why);
}

// Scaling A by 4^k must scale L by exactly 2^k: multiplying by a power of two
// only changes exponents, so correctly rounded arithmetic rounds identically
// at every scale (as long as nothing overflows or goes subnormal).
template <typename T>
void testCholeskyScaleInvariance() {
    const std::vector<double> base = {3, 1,
                                      1, 5};
    const int k = std::is_same_v<T, kf::float16_t> ? 3 : 10; // keeps 4^k * A inside float16's range

    std::string why;
    const auto reference = runCholesky<T, 2>(makeMatrix<T, 2>(base));
    bool ok = reference.outcome == CholeskyOutcome::Factored;
    if (!ok) {
        why = "unscaled [[3,1],[1,5]]: cholesky " + outcomeText(reference);
    }
    for (int sign : {+1, -1}) {
        if (!ok) {
            break;
        }
        const int power = sign * k;
        std::vector<double> scaled = base;
        for (double& v : scaled) {
            v = std::ldexp(v, 2 * power);
        }
        const auto run = runCholesky<T, 2>(makeMatrix<T, 2>(scaled));
        const std::string scaleName = "A * 2^" + std::to_string(2 * power);
        if (run.outcome != CholeskyOutcome::Factored) {
            ok = false;
            why = scaleName + ": cholesky " + outcomeText(run);
            break;
        }
        for (int i = 0; ok && i < 2; i++) {
            for (int j = 0; ok && j < 2; j++) {
                const double expected = std::ldexp(entry(reference.L, i, j), power);
                if (entry(run.L, i, j) != expected) {
                    ok = false;
                    why = scaleName + ": L[" + std::to_string(i) + "," + std::to_string(j) + "] = " +
                          num(entry(run.L, i, j)) + ", expected exactly " + num(expected) + " (2^" +
                          std::to_string(power) + " times the unscaled L; differs by " +
                          num(entry(run.L, i, j) - expected) + ")";
                }
            }
        }
    }
    report(choleskyLabel<T>("scaling A by 4^k scales L by exactly 2^k").c_str(), ok, why);
}

template <typename T>
void testCholesky() {
    testCholeskyExact<T, 2>(kExactL2);
    testCholeskyExact<T, 4>(kExactL4);
    testCholeskyRandomSpd<T, 2>();
    testCholeskyRandomSpd<T, 4>();
    testCholeskyRejects<T>();
    testCholeskyScaleInvariance<T>();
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

    // After the queue tests: a Cholesky test that times out leaves a spinning
    // thread behind, which would slow down timing-sensitive tests.
    testCholesky<kf::float16_t>();
    testCholesky<kf::float32_t>();
    testCholesky<kf::float64_t>();

    std::printf("%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
