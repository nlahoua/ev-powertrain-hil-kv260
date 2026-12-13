// SPDX-License-Identifier: MIT
#ifndef SHIM_HLS_STREAM_H
#define SHIM_HLS_STREAM_H

#include <cstddef>
#include <deque>
#include <stdexcept>

/*
 * Lightweight C++17 host-simulation shim for Xilinx <hls_stream.h>.
 * Models FIFO semantics via std::deque<T> for sequential DATAFLOW C-sim.
 */
namespace hls {

template <typename T>
class stream {
    std::deque<T> queue_;

public:
    stream() = default;
    explicit stream(const char * /*name*/) {}

    void write(const T &val) {
        queue_.push_back(val);
    }

    T read() {
        if (queue_.empty()) {
            throw std::runtime_error("hls::stream::read() on empty stream");
        }
        T val = queue_.front();
        queue_.pop_front();
        return val;
    }

    bool empty() const {
        return queue_.empty();
    }

    std::size_t size() const {
        return queue_.size();
    }
};

} /* namespace hls */

#endif /* SHIM_HLS_STREAM_H */
