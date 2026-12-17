// Binary min-heap over node ids 0..n-1 that supports decrease-key in O(log n).
//
// pos_[v] is v's index in the heap array, or -1 if v is not in the heap. Keys are
// (primary, secondary) pairs: smaller primary first; on ties, LARGER secondary first.
// A* passes (f, g) so that, among equal f, the node that is deeper (closer to the
// target) is expanded first.
#pragma once

#include <cassert>
#include <utility>
#include <vector>

namespace nav {

class IndexedHeap {
  public:
    struct Key {
        double primary;
        double secondary;
    };

    explicit IndexedHeap(int n = 0) : pos_(n, -1) {}
    void resize(int n) { pos_.assign(n, -1), heap_.clear(); }

    bool empty() const { return heap_.empty(); }
    std::size_t size() const { return heap_.size(); }
    bool contains(int v) const { return pos_[v] != -1; }

    // Inserts v, or lowers its key if v is present with a larger key.
    // Returns true if this was a decrease-key on an existing entry.
    bool push_or_decrease(int v, Key k) {
        if (pos_[v] == -1) {
            heap_.push_back({v, k});
            pos_[v] = static_cast<int>(heap_.size()) - 1;
            sift_up(pos_[v]);
            return false;
        }
        Entry& e = heap_[pos_[v]];
        if (!less(k, e.key)) return false;
        e.key = k;
        sift_up(pos_[v]);
        return true;
    }

    int top() const { return heap_[0].node; }
    Key top_key() const { return heap_[0].key; }

    int pop() {
        assert(!heap_.empty());
        const int v = heap_[0].node;
        move(static_cast<int>(heap_.size()) - 1, 0);
        heap_.pop_back();
        pos_[v] = -1;
        if (!heap_.empty()) sift_down(0);
        return v;
    }

    // Removes every remaining entry in O(size), leaving pos_ all -1 again.
    void clear() {
        for (const Entry& e : heap_) pos_[e.node] = -1;
        heap_.clear();
    }

    static bool less(const Key& a, const Key& b) {
        if (a.primary != b.primary) return a.primary < b.primary;
        return a.secondary > b.secondary;
    }

  private:
    struct Entry {
        int node;
        Key key;
    };

    void move(int from, int to) {
        heap_[to] = heap_[from];
        pos_[heap_[to].node] = to;
    }

    void sift_up(int i) {
        Entry x = heap_[i];
        while (i > 0) {
            const int p = (i - 1) / 2;
            if (!less(x.key, heap_[p].key)) break;
            move(p, i);
            i = p;
        }
        heap_[i] = x;
        pos_[x.node] = i;
    }

    void sift_down(int i) {
        Entry x = heap_[i];
        const int n = static_cast<int>(heap_.size());
        while (true) {
            int c = 2 * i + 1;
            if (c >= n) break;
            if (c + 1 < n && less(heap_[c + 1].key, heap_[c].key)) ++c;
            if (!less(heap_[c].key, x.key)) break;
            move(c, i);
            i = c;
        }
        heap_[i] = x;
        pos_[x.node] = i;
    }

    std::vector<int> pos_;
    std::vector<Entry> heap_;
};

}  // namespace nav
