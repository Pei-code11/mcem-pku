// Copyright 2016 The Draco Authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// File containing a basic set of bit manipulation utilities used within the
// Draco library.

#ifndef DRACO_CORE_BIT_UTILS_H_
#define DRACO_CORE_BIT_UTILS_H_

#include <inttypes.h>
#include <stdint.h>
#include<vector>
#include <type_traits>
#include <fstream>

#if defined(_MSC_VER)
#include <intrin.h>
#endif  // defined(_MSC_VER)

namespace draco {

// Returns the number of '1' bits within the input 32 bit integer.
inline int CountOneBits32(uint32_t n) {
  n -= ((n >> 1) & 0x55555555);
  n = ((n >> 2) & 0x33333333) + (n & 0x33333333);
  return (((n + (n >> 4)) & 0xF0F0F0F) * 0x1010101) >> 24;
}

inline uint32_t ReverseBits32(uint32_t n) {
  n = ((n >> 1) & 0x55555555) | ((n & 0x55555555) << 1);
  n = ((n >> 2) & 0x33333333) | ((n & 0x33333333) << 2);
  n = ((n >> 4) & 0x0F0F0F0F) | ((n & 0x0F0F0F0F) << 4);
  n = ((n >> 8) & 0x00FF00FF) | ((n & 0x00FF00FF) << 8);
  return (n >> 16) | (n << 16);
}

// Copies the |nbits| from the src integer into the |dst| integer using the
// provided bit offsets |dst_offset| and |src_offset|.
inline void CopyBits32(uint32_t *dst, int dst_offset, uint32_t src,
                       int src_offset, int nbits) {
  const uint32_t mask = (~static_cast<uint32_t>(0)) >> (32 - nbits)
                                                           << dst_offset;
  *dst = (*dst & (~mask)) | (((src >> src_offset) << dst_offset) & mask);
}

// Returns the location of the most significant bit in the input integer |n|.
// The functionality is not defined for |n == 0|.
inline int MostSignificantBit(uint32_t n) {
#if defined(__GNUC__)
  return 31 ^ __builtin_clz(n);
#elif defined(_MSC_VER)

  unsigned long where;
  _BitScanReverse(&where, n);
  return (int)where;
#else
  // TODO(fgalligan): Optimize this code.
  int msb = -1;
  while (n != 0) {
    msb++;
    n >>= 1;
  }
  return msb;
#endif
}

// Helper function that converts signed integer values into unsigned integer
// symbols that can be encoded using an entropy encoder.
void ConvertSignedIntsToSymbols(const int32_t *in, int in_values,
                                uint32_t *out);

// Converts unsigned integer symbols encoded with an entropy encoder back to
// signed values.
void ConvertSymbolsToSignedInts(const uint32_t *in, int in_values,
                                int32_t *out);

// Helper function that converts a single signed integer value into an unsigned
// integer symbol that can be encoded using an entropy encoder.
template <class IntTypeT>
typename std::make_unsigned<IntTypeT>::type ConvertSignedIntToSymbol(
    IntTypeT val) {
  typedef typename std::make_unsigned<IntTypeT>::type UnsignedType;
  static_assert(std::is_integral<IntTypeT>::value, "IntTypeT is not integral.");
  // Early exit if val is positive.
  if (val >= 0) {
    return static_cast<UnsignedType>(val) << 1;
  }
  val = -(val + 1);  // Map -1 to 0, -2 to -1, etc..
  UnsignedType ret = static_cast<UnsignedType>(val);
  ret <<= 1;
  ret |= 1;
  return ret;
}

// Converts a single unsigned integer symbol encoded with an entropy encoder
// back to a signed value.
template <class IntTypeT>
typename std::make_signed<IntTypeT>::type ConvertSymbolToSignedInt(
    IntTypeT val) {
  static_assert(std::is_integral<IntTypeT>::value, "IntTypeT is not integral.");
  typedef typename std::make_signed<IntTypeT>::type SignedType;
  const bool is_positive = !static_cast<bool>(val & 1);
  val >>= 1;
  if (is_positive) {
    return static_cast<SignedType>(val);
  }
  SignedType ret = static_cast<SignedType>(val);
  ret = -ret - 1;
  return ret;
}

}  // namespace draco


enum class Endianness { BIG = 0, LITTLE = 1 };

//----------------------------------------------------------------------------

inline Endianness systemEndianness() {
  uint32_t num = 1;
  return (*(reinterpret_cast<char*>(&num)) == 1) ? Endianness::LITTLE
                                                 : Endianness::BIG;
}

//============================================================================

struct Bitstream {
  Bitstream() : endianness(systemEndianness()) {}

  size_t size() const { return buffer.size(); }
  void resize(const size_t sz) { return buffer.resize(sz); }
  std::vector<uint8_t>& vector() { return buffer; }

  template <typename T>
  void write(const T u) {
    union {
      T u;
      uint8_t u8[sizeof(T)];
    } source{};
    source.u = u;
    if (systemEndianness() == Endianness::LITTLE) {
      for (size_t k = 0; k < sizeof(T); k++) {
        buffer.push_back(source.u8[k]);
      }
    } else {
      for (size_t k = 0; k < sizeof(T); k++) {
        buffer.push_back(source.u8[sizeof(T) - k - 1]);
      }
    }
  }

  template <typename UintTypeT>
  void writeVarUint(const UintTypeT u) {
    // byte msb set signals extension - 7 useful bits per byte
    const uint8_t out = u & 0x7f;
    if (u >= 0x80) {
      write(static_cast<uint8_t>(out | 0x80));
      writeVarUint(u >> 7);
      return;
    }
    write(out);
  }

  template <typename UintTypeT>
  void readVarUint(UintTypeT& u, size_t& counter) const {
    uint8_t in;
    read(in, counter);
    if (in & 0x80) {  // decode next byte if available
      readVarUint(u, counter);
      // then append decoded info from this byte.
      u <<= 7;
      u |= in & 0x7f;
    } else {  // last byte
      u = in;
    }
  }

  // TODO: bette handling of float for bounding box storage
  template <typename T>
  void writeRaw(const T u) {
    const uint8_t* data = (const uint8_t*)&u;
    for (size_t k = 0; k < sizeof(T); k++) {
      buffer.push_back(data[k]);
    }
  }

  // TODO: bette handling of float for bounding box storage
  template <typename T>
  void readRaw(T& u, size_t& counter) const {
    uint8_t* data = (uint8_t*)&u;
    for (size_t k = 0; k < sizeof(T); k++) {
      data[k] = buffer[counter++];
    }
  }

  template <typename T>
  bool read(T& u, size_t& counter) const {
    union {
      T u;
      uint8_t u8[sizeof(T)];
    } dest;

    if (counter + sizeof(T) > size()) {
      return false;
    }

    if (systemEndianness() == Endianness::LITTLE) {
      for (size_t k = 0; k < sizeof(T); k++) {
        dest.u8[k] = buffer[counter++];
      }
    } else {
      for (size_t k = 0; k < sizeof(T); k++) {
        dest.u8[sizeof(T) - k - 1] = buffer[counter++];
      }
    }
    u = dest.u;
    return true;
  }

  bool save(std::ofstream& file) const {
    if (!file.is_open()) {
      return false;
    }
    file.write(reinterpret_cast<const char*>(buffer.data()), buffer.size());
    return true;
  }

  bool save(const std::string& fileName) const {
    std::ofstream file(fileName, std::ios::binary);
    return save(file);
  }

  const Endianness endianness;
  std::vector<uint8_t> buffer;
};

struct BistreamPosition {
  uint64_t bytes_;
  uint8_t bits_;
};

// bit parser used for qt/qp aligned values
// TODO - replace with unified parser
class BitstreamRef {
 public:
  BitstreamRef(std::vector<uint8_t>& data) : data_(data) {
    position_.bytes_ = 0;
    position_.bits_ = 0;
  }
  ~BitstreamRef(){};
  void beginning() {
    position_.bits_ = 0;
    position_.bytes_ = 0;
  }
  uint8_t* buffer() { return data_.data(); }

  uint64_t& size() { return position_.bytes_; }
  BistreamPosition getPosition() { return position_; }
  void setPosition(BistreamPosition& val) { position_ = val; }
  bool byteAligned() { return (position_.bits_ == 0); }

  inline uint32_t read(uint8_t bits, bool bFullStream = false) {
    uint32_t code = read(bits, position_);
    return code;
  }
  template <typename T>
  void write(T value, uint8_t bits, bool bFullStream = false) {
    write(static_cast<uint32_t>(value), bits, position_);
  }

 private:
  inline uint32_t read(uint8_t bits, BistreamPosition& pos) {
    uint32_t value = 0;
    for (size_t i = 0; i < bits; i++) {
      value |= ((data_[pos.bytes_] >> (7 - pos.bits_)) & 1) << (bits - 1 - i);
      if (pos.bits_ == 7) {
        pos.bytes_++;
        pos.bits_ = 0;
      } else {
        pos.bits_++;
      }
    }
    return value;
  }

  inline void write(uint32_t value, uint8_t bits, BistreamPosition& pos) {
    // if (pos.bytes_ + bits + 64 >= data_.size()) { realloc(); }
    for (size_t i = 0; i < bits; i++) {
      if (pos.bytes_ >= data_.size()) {
        data_.resize(pos.bytes_ + 1);
      }  // for simplicity not perfs
      data_[pos.bytes_] |= ((value >> (bits - 1 - i)) & 1) << (7 - pos.bits_);
      if (pos.bits_ == 7) {
        pos.bytes_++;
        pos.bits_ = 0;
      } else {
        pos.bits_++;
      }
    }
  }
  std::vector<uint8_t>& data_;
  BistreamPosition position_;
};
#endif  // DRACO_CORE_BIT_UTILS_H_
