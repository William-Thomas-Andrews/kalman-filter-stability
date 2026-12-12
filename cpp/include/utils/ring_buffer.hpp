#pragma once

#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace utils {

    template <typename T>
    class RingBuffer {
        public:
            /// @brief Empty constructor
            RingBuffer() : data(100), front(0), back(0), size(0) {}

            /// @brief Initial size empty constructor
            RingBuffer(const int32_t initialSize) : data(std::max(100, 2 * initialSize)), front(0), back(0), size(initialSize) {}

            /// @brief Vector input constructor
            RingBuffer(const std::vector<T>& inputData) : data(inputData), front(0), back(inputData.size() - 1), size(inputData.size()) {
                data.resize(2 * inputData.size());
            }

            /// @brief Copy constructor
            RingBuffer(const RingBuffer& other) : data(other.data), front(other.front), back(other.back), size(other.size) {}

            /// @brief Copy assignment operator
            RingBuffer& operator=(const RingBuffer& other) {
                data = other.data;
                front = other.front;
                back = other.back;
                size = other.size;
                return *this;
            }

            /// @brief Move constructor
            RingBuffer(RingBuffer&& other) noexcept : data(std::move(other.data)), front(std::move(other.front)), back(std::move(other.back)), size(std::move(other.size)) {}

            /// @brief Move assignment operator
            RingBuffer& operator=(RingBuffer&& other) noexcept {
                data = std::move(other.data);
                front = std::move(other.front);
                back = std::move(other.back);
                size = std::move(other.size);
                return *this;
            }

            /// @brief Buffer expand operation
            void expand() {
                std::vector<T> newData;
                if (front < back) {
                    for (size_t i = front; i <= back; i++) {
                        newData.push_back(data[i]);
                    }
                } else {
                    for (size_t i = front; i < data.size(); i++) {
                        newData.push_back(data[i]);
                    }
                    for (size_t i = 0; i <= back; i++) {
                        newData.push_back(data[i]);
                    }
                }
                front = 0;
                back = newData.size() - 1;
                newData.resize(2 * newData.size());
                data = std::move(newData);
            }

            /// @brief Get front element
            T& getFront() {
                return data[front];
            }

            /// @brief Get back element
            T& getBack() {
                return data[back];
            }

            /// @brief Push front operation
            void push_front(T& value) {
                if (size == data.size()) {
                    throw std::runtime_error("Error: cannot push to full queue.");
                }
                if (size + 1 == data.size()) {
                    expand();
                }
                if (size > 0) {
                    if (front == 0) {
                        front = data.size() - 1;
                    } else {
                        front--;
                    }
                }
                data[front] = value; // push value to the front of the queue
                size++;
            }

            /// @brief Push back operation
            void push_back(T& value) {
                if (size == data.size()) {
                    throw std::runtime_error("Error: cannot push to full queue.");
                }
                if (size + 1 == data.size()) {
                    expand();
                }
                if (size > 0) {
                    if (back == data.size() - 1) {
                        back = 0;
                    } else {
                        back++;
                    }
                }
                data[back] = value; // push value to the back of the queue
                size++;
            }

            /// @brief Pop operation
            T pop_front() {
                if (size == 0) {
                    throw std::runtime_error("Error: cannot pop from empty queue.");
                }
                T popped = data[front];
                if (size != 1) {
                    if (front == data.size() - 1) {
                        front = 0;
                    } else {
                        front++;
                    }
                }
                size--;
                return popped;
            }

            /// @brief Pop operation
            T pop_back() {
                if (size == 0) {
                    throw std::runtime_error("Error: cannot pop from empty queue.");
                } 
                T popped = data[back];
                if (size != 1) {
                    if (back == 0) {
                        back = data.size() - 1;
                    } else {
                        back--;
                    }
                }   
                size--;
                return popped;
            }

            /// @brief Check if buffer empty
            bool empty() {
                return size == 0;
            }

            /// @brief Print for debugging
            void debugPrint(size_t maxSlots = 8) const {
                std::ostream& os = std::cout; 
                os << "cap=" << data.size() << " size=" << size
                << " front=" << front << " back=" << back << '\n';
                for (size_t i = 0; i < std::min(maxSlots, data.size()); i++) {
                    os << "  [" << i << ']' << (i == front ? 'F' : ' ') << (i == back ? 'B' : ' ') << ' ';
                    if constexpr (requires { os << data[i]; }) os << data[i];
                    else os << '?';
                    os << '\n';
                }
            }

        private:
            std::vector<T> data; // queue format: [..., front, ..., back, ...]
            size_t front;
            size_t back;
            size_t size;
    };

} // namespace utils