#pragma once

#include <atomic>
#include <cstddef>
#include <vector>

namespace projectmorse::core {

template <typename T>
class SpscRingBuffer {
public:
    explicit SpscRingBuffer(size_t capacity)
        : buffer_(capacity + 1), capacity_(capacity + 1) {}

    size_t capacity() const { return capacity_ - 1; }

    size_t size() const {
        const size_t head = head_.load(std::memory_order_acquire);
        const size_t tail = tail_.load(std::memory_order_acquire);
        if (head >= tail) {
            return head - tail;
        }
        return capacity_ - tail + head;
    }

    size_t push(const T* input, size_t count) {
        size_t pushed = 0;
        while (pushed < count) {
            const size_t head = head_.load(std::memory_order_relaxed);
            const size_t next = increment(head);
            if (next == tail_.load(std::memory_order_acquire)) {
                break;
            }
            buffer_[head] = input[pushed];
            head_.store(next, std::memory_order_release);
            ++pushed;
        }
        return pushed;
    }

    size_t pop(T* output, size_t max_count) {
        size_t popped = 0;
        while (popped < max_count) {
            const size_t tail = tail_.load(std::memory_order_relaxed);
            if (tail == head_.load(std::memory_order_acquire)) {
                break;
            }
            output[popped] = buffer_[tail];
            tail_.store(increment(tail), std::memory_order_release);
            ++popped;
        }
        return popped;
    }

    void clear() {
        const size_t head = head_.load(std::memory_order_acquire);
        tail_.store(head, std::memory_order_release);
    }

private:
    size_t increment(size_t idx) const {
        ++idx;
        if (idx == capacity_) {
            idx = 0;
        }
        return idx;
    }

    std::vector<T> buffer_;
    size_t capacity_;
    std::atomic<size_t> head_{0};
    std::atomic<size_t> tail_{0};
};

}  // namespace projectmorse::core
