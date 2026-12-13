// SPDX-License-Identifier: MIT
#ifndef SHIM_AP_INT_H
#define SHIM_AP_INT_H

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>

/*
 * Lightweight C++17 host-simulation shim for Xilinx <ap_int.h>.
 * Supports arbitrary-width ap_uint<N> storage and bit-slice .range(hi, lo)
 * read/write operations required for off-board Vitis HLS C-simulation.
 */
template <int N>
class ap_uint {
    static_assert(N > 0, "ap_uint<N> requires N > 0");
    static constexpr std::size_t kWords = static_cast<std::size_t>((N + 63) / 64);

    std::array<uint64_t, kWords> words_{};

    void mask_top() {
        constexpr int rem = N % 64;
        if (rem != 0) {
            words_[kWords - 1] &= (uint64_t{1} << rem) - 1u;
        }
    }

    uint64_t read_slice(int hi, int lo) const {
        assert(lo >= 0 && hi >= lo && hi < N);
        assert((hi - lo + 1) <= 64);
        uint64_t out = 0;
        for (int b = lo; b <= hi; ++b) {
            std::size_t wi = static_cast<std::size_t>(b / 64);
            int bi = b % 64;
            uint64_t bit = (words_[wi] >> bi) & uint64_t{1};
            out |= (bit << (b - lo));
        }
        return out;
    }

    void write_slice(int hi, int lo, uint64_t val) {
        assert(lo >= 0 && hi >= lo && hi < N);
        assert((hi - lo + 1) <= 64);
        for (int b = lo; b <= hi; ++b) {
            std::size_t wi = static_cast<std::size_t>(b / 64);
            int bi = b % 64;
            uint64_t bit = (val >> (b - lo)) & uint64_t{1};
            words_[wi] = (words_[wi] & ~(uint64_t{1} << bi)) | (bit << bi);
        }
        mask_top();
    }

public:
    class RangeRef {
        ap_uint *parent_;
        int hi_;
        int lo_;

    public:
        RangeRef(ap_uint *parent, int hi, int lo)
            : parent_(parent), hi_(hi), lo_(lo) {}

        RangeRef &operator=(uint64_t val) {
            parent_->write_slice(hi_, lo_, val);
            return *this;
        }

        RangeRef &operator=(const RangeRef &other) {
            uint64_t v = static_cast<uint64_t>(other);
            parent_->write_slice(hi_, lo_, v);
            return *this;
        }

        operator uint64_t() const {
            return parent_->read_slice(hi_, lo_);
        }
    };

    ap_uint() = default;

    ap_uint(uint64_t v) {
        words_.fill(0);
        words_[0] = v;
        mask_top();
    }

    ap_uint &operator=(uint64_t v) {
        words_.fill(0);
        words_[0] = v;
        mask_top();
        return *this;
    }

    RangeRef range(int hi, int lo) {
        return RangeRef(this, hi, lo);
    }

    uint64_t range(int hi, int lo) const {
        return read_slice(hi, lo);
    }
};

#endif /* SHIM_AP_INT_H */
