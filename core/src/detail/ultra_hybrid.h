/* ultra_hybrid.h — HYBRID mapping: a bounded band window scrolled over a room larger than the
 * device's RAM, streaming evicted cells to the server (docs/19). C++ internal, zero heap.
 *
 * The mapper runs on a small fixed band grid (band_cols × band_rows, band_rows fixed at 3). This
 * session keeps the car inside the band: after each tick it recenters the window on the car's cell,
 * flushing the line(s) that scroll out (via a caller flush callback → a `map_chunk`) and calling
 * UltraMapperCore::shiftCoords() to renumber the mapper's coordinates so the FSM continues
 * seamlessly. The global map lives on the server; the band is only the local working window.
 *
 * Coordinate model: the mapper works in LOCAL band cells [0,cols)×[0,rows). global = local + win.
 * `win_g*0_` is the global coord of local (0,0); it moves as the window scrolls, so global
 * coordinates are stable across scrolls (that is why the server can stitch without rotation).
 *
 * Non-invasive: the mapper FSM is untouched; this is a pure external driver plus two additive
 * accessors on the core (gridMut / shiftCoords).
 */
#ifndef ULTRA_HYBRID_H
#define ULTRA_HYBRID_H

#include "ultra_grid.h"
#include "ultra_mapper_core.h"
#include "ultra_types.h"
#include <stddef.h>
#include <stdint.h>

/* Evicted line of cells. (gx,gy) = global coord of the first cell. horiz=true → a ROW of n cells at
 * increasing x; horiz=false → a COLUMN of n cells at increasing y. `vals` = n cell values (0/1/2).
 * The transport packs this into a docs/19 §7 map_chunk (Mode-A rows have h=1; columns w=1). */
typedef void (*HybridFlushCb)(void *ctx, int gx, int gy, bool horiz, int n, const uint8_t *vals);

/* Region-fetch (docs/19 §5, unblocks wider-than-band). When a line re-enters the band (a
 * previously-flushed row/column comes back into view — e.g. a serpentine return sweep with a
 * band narrower than the room, or re-entry recovery back across a flushed row), the server is
 * asked for its true cell values so local reads (markParallelWalls' UNKNOWN guard) stay correct.
 * Fill out[n] with the n cell values (0/1/2; UNKNOWN for never-seen cells) and return true when
 * the region is available NOW; return false if not ready yet (caller pauses + retries). When no
 * fetch callback is set the band opens re-entering lines as UNKNOWN and horizontal scroll is
 * disabled (v1 vertical-only). */
typedef bool (*HybridFetchCb)(void *ctx, int gx, int gy, bool horiz, int n, uint8_t *out);

class HybridSession {
public:
  /* Bytes of scratch needed: 2 lines (one flushed out, one fetched in) of the longer band edge. */
  static int scratchBytes(int band_cols, int band_rows) {
    return 2 * (band_cols > band_rows ? band_cols : band_rows);
  }

  /* band dims MUST equal the mapper's grid dims; scratch must hold >= scratchBytes(cols,rows).
   * Call once, right after core.begin()+core.start() (before any step). */
  void begin(UltraMapperCore &core, int band_cols, int band_rows, uint8_t *scratch,
             HybridFlushCb cb, void *ctx) {
    cols_ = band_cols;
    rows_ = band_rows;
    maxdim_ = band_cols > band_rows ? band_cols : band_rows;
    scratch_ = scratch;
    cb_ = cb;
    ctx_ = ctx;
    /* define the global frame so the car's start cell is global (0,0) */
    win_gx0_ = -core.cx();
    win_gy0_ = -core.cy();
    chunks_ = 0;
    finished_ = false;
    too_wide_ = false;
    waiting_ = false;
  }

  /* Optionally enable region-fetch (docs/19 §5). With it set, re-entering lines are repopulated
   * from the server (so wider-than-band + re-entry are correct) and horizontal scroll is allowed. */
  void setFetch(HybridFetchCb cb, void *ctx) {
    fetch_cb_ = cb;
    fetch_ctx_ = ctx;
  }

  /* A scroll is blocked waiting for a region-fetch reply — the caller must pause the sweep and
   * call retry() each tick until it clears. Only possible when a fetch callback is set + async. */
  bool waiting() const { return waiting_; }
  void retry(UltraMapperCore &core) { pump(core); }

  /* Call once per tick AFTER core.step(). Recenters the band VERTICALLY on the car, flushing
   * evicted rows. The car moves <= 1 cell/tick, so at most one scroll fires. If the car would need
   * a HORIZONTAL scroll (its per-row X-span exceeds band_cols) the map cannot be produced correctly
   * in v1 (docs/19 §5 — needs v2 region-fetch), so this sets tooWide() and stops; the caller must
   * halt + report (never corrupt). With band_cols sized from free RAM this never triggers. */
  void pump(UltraMapperCore &core) {
    if (finished_ || too_wide_)
      return;
    waiting_ = false;
    while (core.cy() >= rows_ - 1) { if (!scrollUpFlushTop(core)) return; }
    while (core.cy() <= 0)         { if (!scrollDownFlushBot(core)) return; }
    if (fetch_cb_ && cols_ >= 6) {
      /* Keep a 2-cell horizontal margin so tryCommitRoundoff + cellAhead in the same step()
       * never writes past [0, cols_) before pump() scrolls the band. */
      while (core.cx() >= cols_ - 2) { if (!scrollLeftFlushLeft(core)) return; }
      while (core.cx() <= 1)         { if (!scrollRightFlushRight(core)) return; }
    } else if (core.cx() >= cols_ - 1 || core.cx() <= 0) {
      if (!fetch_cb_) {
        too_wide_ = true; /* v1 vertical-only: no server to repopulate re-entering columns (§5) */
        return;
      }
      while (core.cx() >= cols_ - 1) { if (!scrollLeftFlushLeft(core)) return; }
      while (core.cx() <= 0)         { if (!scrollRightFlushRight(core)) return; }
    }
  }

  bool tooWide() const { return too_wide_; }
  int winGx0() const { return win_gx0_; }
  int winGy0() const { return win_gy0_; }

  /* Flush all resident band rows without ending the session (used before external EXPLORE planning). */
  void flushBand(UltraMapperCore &core) {
    if (finished_)
      return;
    UltraGrid &g = core.gridMut();
    for (int ly = 0; ly < rows_; ++ly) {
      for (int lx = 0; lx < cols_; ++lx)
        scratch_[lx] = g.get(lx, ly);
      cb_(ctx_, win_gx0_, win_gy0_ + ly, true, cols_, scratch_);
      chunks_++;
    }
  }

  /* At end of mapping (state STOPPED): flush every remaining band cell (the final window). */
  void finish(UltraMapperCore &core) {
    if (finished_)
      return;
    UltraGrid &g = core.gridMut();
    for (int ly = 0; ly < rows_; ++ly) {
      for (int lx = 0; lx < cols_; ++lx)
        scratch_[lx] = g.get(lx, ly);
      cb_(ctx_, win_gx0_, win_gy0_ + ly, true, cols_, scratch_);
    }
    finished_ = true;
  }

  uint32_t chunksFlushed() const { return chunks_; }

private:
  /* Fill out[n] for a line re-entering the band: server values via the fetch callback, else
   * UNKNOWN. Returns false only if the callback exists but the region isn't ready yet (async). */
  bool fetchLine(bool horiz, int gx, int gy, int n, uint8_t *out) {
    if (!fetch_cb_) {
      for (int i = 0; i < n; ++i)
        out[i] = CELL_UNKNOWN;
      return true;
    }
    return fetch_cb_(fetch_ctx_, gx, gy, horiz, n, out);
  }

  /* Each scroll: (1) fetch the incoming line FIRST (so a not-ready fetch aborts with no mutation),
   * (2) flush the outgoing line, (3) slide the band, (4) write the fetched incoming line, (5) move
   * the window + renumber the mapper. Returns false (waiting_) if the incoming fetch isn't ready. */

  /* flush top row (2 rows behind the car → final), slide up, bring in the row below the band. */
  bool scrollUpFlushTop(UltraMapperCore &core) {
    uint8_t *fb = scratch_ + maxdim_;
    if (!fetchLine(true, win_gx0_, win_gy0_ + rows_, cols_, fb)) { waiting_ = true; return false; }
    UltraGrid &g = core.gridMut();
    for (int lx = 0; lx < cols_; ++lx) scratch_[lx] = g.get(lx, 0);
    cb_(ctx_, win_gx0_, win_gy0_, true, cols_, scratch_);
    chunks_++;
    for (int ly = 0; ly < rows_ - 1; ++ly)
      for (int lx = 0; lx < cols_; ++lx) g.set(lx, ly, g.get(lx, ly + 1));
    for (int lx = 0; lx < cols_; ++lx) g.set(lx, rows_ - 1, fb[lx]);
    win_gy0_ += 1;
    core.shiftCoords(0, -1);
    return true;
  }
  /* flush bottom row, slide down, bring in the row above the band (car backed upward). */
  bool scrollDownFlushBot(UltraMapperCore &core) {
    uint8_t *fb = scratch_ + maxdim_;
    if (!fetchLine(true, win_gx0_, win_gy0_ - 1, cols_, fb)) { waiting_ = true; return false; }
    UltraGrid &g = core.gridMut();
    for (int lx = 0; lx < cols_; ++lx) scratch_[lx] = g.get(lx, rows_ - 1);
    cb_(ctx_, win_gx0_, win_gy0_ + rows_ - 1, true, cols_, scratch_);
    chunks_++;
    for (int ly = rows_ - 1; ly > 0; --ly)
      for (int lx = 0; lx < cols_; ++lx) g.set(lx, ly, g.get(lx, ly - 1));
    for (int lx = 0; lx < cols_; ++lx) g.set(lx, 0, fb[lx]);
    win_gy0_ -= 1;
    core.shiftCoords(0, +1);
    return true;
  }
  /* flush left column, slide left, bring in the column to the band's right (Mode B, fetch on). */
  bool scrollLeftFlushLeft(UltraMapperCore &core) {
    uint8_t *fb = scratch_ + maxdim_;
    if (!fetchLine(false, win_gx0_ + cols_, win_gy0_, rows_, fb)) { waiting_ = true; return false; }
    UltraGrid &g = core.gridMut();
    for (int ly = 0; ly < rows_; ++ly) scratch_[ly] = g.get(0, ly);
    cb_(ctx_, win_gx0_, win_gy0_, false, rows_, scratch_);
    chunks_++;
    for (int lx = 0; lx < cols_ - 1; ++lx)
      for (int ly = 0; ly < rows_; ++ly) g.set(lx, ly, g.get(lx + 1, ly));
    for (int ly = 0; ly < rows_; ++ly) g.set(cols_ - 1, ly, fb[ly]);
    win_gx0_ += 1;
    core.shiftCoords(-1, 0);
    return true;
  }
  /* flush right column, slide right, bring in the column to the band's left (Mode B reverse). */
  bool scrollRightFlushRight(UltraMapperCore &core) {
    uint8_t *fb = scratch_ + maxdim_;
    if (!fetchLine(false, win_gx0_ - 1, win_gy0_, rows_, fb)) { waiting_ = true; return false; }
    UltraGrid &g = core.gridMut();
    for (int ly = 0; ly < rows_; ++ly) scratch_[ly] = g.get(cols_ - 1, ly);
    cb_(ctx_, win_gx0_ + cols_ - 1, win_gy0_, false, rows_, scratch_);
    chunks_++;
    for (int lx = cols_ - 1; lx > 0; --lx)
      for (int ly = 0; ly < rows_; ++ly) g.set(lx, ly, g.get(lx - 1, ly));
    for (int ly = 0; ly < rows_; ++ly) g.set(0, ly, fb[ly]);
    win_gx0_ -= 1;
    core.shiftCoords(+1, 0);
    return true;
  }

  int cols_ = 0, rows_ = 0, maxdim_ = 0;
  int win_gx0_ = 0, win_gy0_ = 0;
  uint8_t *scratch_ = nullptr; /* needs 2*maxdim_ bytes: [0,maxdim_) flush, [maxdim_,2*maxdim_) fetch */
  HybridFlushCb cb_ = nullptr;
  void *ctx_ = nullptr;
  HybridFetchCb fetch_cb_ = nullptr;
  void *fetch_ctx_ = nullptr;
  uint32_t chunks_ = 0;
  bool finished_ = false;
  bool too_wide_ = false;
  bool waiting_ = false;
};

#endif /* ULTRA_HYBRID_H */
