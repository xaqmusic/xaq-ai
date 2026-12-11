// =============================================================================
// ordered_replay.hpp -- rebuild an unordered container in a saved iteration order
// =============================================================================
//
// A restored brain must tick on exactly as the saved one would (Module.hpp's restore contract).  Hash
// containers break that silently: a restored std::unordered_map holds the same entries in a DIFFERENT
// iteration order, and the order leaks into behaviour wherever a loop sums floats, breaks a tie, or picks
// the first match (the GNG's neighbour updates and pruning, an EPM's transition totals).  The shadow
// check (OGMA_SHADOW_AT, godot_host OgmaBrain.cpp) found every EPM drifting this way after one tick
// (2026-11-28).
//
// The rebuild: the same bucket count, then the entries inserted in REVERSE of the saved iteration order.
// With libstdc++'s node-based hashtable (one forward list; a node goes to the front of its bucket's run,
// and a run whose bucket was empty goes to the front of the list) this reproduces the iteration order,
// and later inserts and erases then evolve identically.  Checked on 500 random insert/erase histories,
// including continued evolution (2026-11-28).  It is a property of libstdc++, not of the standard: the
// laptop and the Pi both build with it.  A container rebuilt this way is a byte-faithful continuation;
// any other rebuild is the same content in an order the run never had.
#pragma once

#include <cstddef>

namespace ami_ogma::detail {

// Rebuild `m` from `ordered` (its entries in the saved iteration order) at `bucket_count`.
// put(container, element) inserts one element.
template <class C, class Seq, class Put>
void replay_ordered(C& m, std::size_t bucket_count, Seq const& ordered, Put put) {
    C fresh;
    if (bucket_count > 0) fresh.rehash(bucket_count);
    for (auto it = ordered.rbegin(); it != ordered.rend(); ++it) put(fresh, *it);
    m.swap(fresh);
}

}  // namespace ami_ogma::detail
