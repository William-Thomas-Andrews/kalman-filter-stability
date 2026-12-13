#pragma once

#include "utils/ring_buffer.hpp"

#include <optional>
#include <queue>
#include <memory>
#include <mutex>
#include <condition_variable>

namespace utils {

template <typename T>
class Queue {        
    public:
        /// @brief Empty constructor
        Queue() {}

        /// @brief Copy constructor
        Queue(const Queue& other) {
            std::lock_guard<std::mutex> lk(other.mut); // lock; unlocks when out of scope
            ringBuffer = other.ringBuffer;
        }

        /// @brief Copy assignment operator
        Queue& operator=(const Queue& other) {
            std::lock_guard<std::mutex> lk(other.mut); // lock; unlocks when out of scope
            ringBuffer = other.ringBuffer;
        }

        /// @brief Push element to queue
        void push(T& value) {
            std::lock_guard<std::mutex> lk(mut);
            ringBuffer.push_back(value);
            dataCondition.notify_one();
        }

        /// @brief Pop element from queue
        void pop() {
            std::lock_guard<std::mutex> lk(mut);
            ringBuffer.pop_front();
        }

        /// @brief Signal queue shutdown (no more pops)
        void signalShutdown() {
            std::unique_lock<std::mutex> lk(mut);
            shutdown = true;
            dataCondition.notify_all();
        }

        /// @brief Wait for queue not empty to pop
        bool wait_and_pop(T& value) {
            std::unique_lock<std::mutex> lk(mut);
            dataCondition.wait(lk, [this]{ return !ringBuffer.empty() || shutdown; });
            if (!ringBuffer.empty()) {
                value = ringBuffer.pop_front();
                return true;
            }
            return false;
        }

        /// @brief Attempt a pop from queue
        bool try_pop(T& value) {
            std::lock_guard<std::mutex> lk(mut);
            if (ringBuffer.empty()) {
                return false;
            }
            value = ringBuffer.getFront();
            ringBuffer.pop_front();
            return true;
        }

        /// @brief Attempt a pop from queue
        std::shared_ptr<T> try_pop() {
            std::lock_guard<std::mutex> lk(mut);
            if (ringBuffer.empty()) {
                return std::shared_ptr<T>();
            }
            std::shared_ptr<T> res(std::make_shared<T>(ringBuffer.getFront()));
            ringBuffer.pop_front();
            return res;
        }

        /// @brief Check if queue empty
        bool empty() {
            std::lock_guard<std::mutex> lk(mut);
            return ringBuffer.empty();
        }

    private:
        mutable std::mutex mut;
        mutable std::mutex shutdownLock;
        RingBuffer<T> ringBuffer;
        std::condition_variable dataCondition;
        bool shutdown = false;
};

} // namespace utils