/* ultra_grid.h — fixed, 2-bit-packed occupancy grid (C++ internal; not part of the
 * extern "C" API).
 *
 * The docs/15 §3B / docs/09 §6.1 optimization: the sim stores the grid as
 * std::vector<std::vector<int>> (4 bytes/cell for a value that is only ever 0/1/2).
 * Here cells are packed 4-per-byte (2 bits each), over a CALLER-PROVIDED buffer so the
 * core does ZERO heap allocation (ultra_begin owns the single allocation; docs/15 §2).
 *
 * Indexing matches the sim's grid_map_[y][x]:  x = column [0,w),  y = row [0,h).
 * Values are ultra_cell_t: 0=UNKNOWN, 1=FREE, 2=WALL. Out-of-bounds get() returns
 * UNKNOWN and set() is a no-op (same defensive behaviour the sim relies on at edges).
 *
 * NOTE: there is intentionally NO expandMap() — on device the arena is fixed and bounded
 * (docs/09 §6.3); growth is handled by the hybrid flush, never a realloc.
 */
#ifndef ULTRA_GRID_H
#define ULTRA_GRID_H

#include "ultra_types.h"
#include <stddef.h>
#include <stdint.h>

class UltraGrid {
public:
  /* Bytes needed to pack w*h cells at 2 bits/cell. */
  static constexpr size_t bytesFor(uint16_t w, uint16_t h) {
    return (static_cast<size_t>(w) * static_cast<size_t>(h) + 3u) / 4u;
  }

  /* Bind to a caller-provided buffer and clear to UNKNOWN. Returns false if the
   * buffer is null/too small or dims are zero. No allocation. */
  bool init(uint16_t w, uint16_t h, uint8_t *buf, size_t buflen) {
    if (buf == nullptr || w == 0 || h == 0 || buflen < bytesFor(w, h))
      return false;
    w_ = w;
    h_ = h;
    buf_ = buf;
    clear(CELL_UNKNOWN);
    return true;
  }

  /* Release the borrowed buffer reference (call before freeing caller-owned memory). */
  void reset() {
    buf_ = nullptr;
    w_ = 0;
    h_ = 0;
  }

  void clear(uint8_t value) {
    const uint8_t v = static_cast<uint8_t>(value & 0x3u);
    const uint8_t fill =
        static_cast<uint8_t>(v | (v << 2) | (v << 4) | (v << 6));
    const size_t n = bytesFor(w_, h_);
    for (size_t i = 0; i < n; ++i)
      buf_[i] = fill;
  }

  inline bool inBounds(int x, int y) const {
    return x >= 0 && y >= 0 && x < static_cast<int>(w_) &&
           y < static_cast<int>(h_);
  }

  uint8_t get(int x, int y) const {
    if (!inBounds(x, y))
      return CELL_UNKNOWN;
    const size_t i = static_cast<size_t>(y) * w_ + static_cast<size_t>(x);
    return static_cast<uint8_t>((buf_[i >> 2] >> ((i & 3u) * 2u)) & 0x3u);
  }

  void set(int x, int y, uint8_t value) {
    if (!inBounds(x, y))
      return;
    const uint8_t v = static_cast<uint8_t>(value & 0x3u);
    const size_t i = static_cast<size_t>(y) * w_ + static_cast<size_t>(x);
    const unsigned shift = static_cast<unsigned>((i & 3u) * 2u);
    uint8_t &b = buf_[i >> 2];
    b = static_cast<uint8_t>((b & ~(0x3u << shift)) | (v << shift));
  }

  uint16_t width() const { return w_; }
  uint16_t height() const { return h_; }

  uint32_t count(uint8_t value) const {
    const uint8_t v = static_cast<uint8_t>(value & 0x3u);
    uint32_t n = 0;
    for (uint16_t y = 0; y < h_; ++y)
      for (uint16_t x = 0; x < w_; ++x)
        if (get(x, y) == v)
          ++n;
    return n;
  }

  /* Borrow the packed buffer (for upload/render via ultra_get_grid_packed). */
  const uint8_t *raw(uint16_t *w, uint16_t *h) const {
    if (w)
      *w = w_;
    if (h)
      *h = h_;
    return buf_;
  }

private:
  uint8_t *buf_ = nullptr;
  uint16_t w_ = 0;
  uint16_t h_ = 0;
};

#endif /* ULTRA_GRID_H */
