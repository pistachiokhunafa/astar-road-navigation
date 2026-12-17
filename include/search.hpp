// Point-to-point shortest paths: Dijkstra and A* (optionally weighted A*).
//
// Both run the same best-first loop. Dijkstra orders the frontier by g(v), the best known
// cost from the source. A* orders it by f(v) = g(v) + w * h(v), where h(v) is a lower bound on
// the remaining cost to the target. With w = 1 and a consistent h, A* returns an optimal path
// and settles a subset of the nodes Dijkstra settles (up to ties).
#pragma once

#include <cstdint>
#include <vector>

#include "graph.hpp"
#include "indexed_heap.hpp"

namespace nav {

// h(v) = scale * great_circle(v, target). With scale <= min over arcs of
// weight(u, v) / great_circle(u, v), h is consistent (proof in the README).
class GreatCircleHeuristic {
  public:
    GreatCircleHeuristic(const Graph& g, double scale) : g_(&g), scale_(scale) {}
    void set_target(int t) { tlat_ = g_->lat(t), tlon_ = g_->lon(t); }
    double operator()(int v) const {
        return scale_ * haversine_m(g_->lat(v), g_->lon(v), tlat_, tlon_);
    }
    double scale() const { return scale_; }

    // Largest scale that keeps h consistent on this graph (min weight / straight-line length).
    static double calibrate(const Graph& g);

  private:
    const Graph* g_;
    double scale_;
    double tlat_ = 0, tlon_ = 0;
};

struct ZeroHeuristic {
    void set_target(int) {}
    double operator()(int) const { return 0.0; }
};

enum class QueueKind { kLazy, kIndexed };

struct SearchStats {
    std::size_t settled = 0;        // nodes popped and finalised ("expanded")
    std::size_t pushes = 0;         // inserts into the priority queue
    std::size_t decrease_keys = 0;  // indexed queue only
    std::size_t stale_pops = 0;     // lazy queue only: outdated entries skipped
    std::size_t relaxations = 0;    // arcs examined
    std::size_t max_queue = 0;      // peak frontier size
};

struct SearchResult {
    Dist dist = kInf;       // kInf if t is unreachable
    std::vector<int> path;  // s ... t, empty if unreachable
    SearchStats stats;
    bool found() const { return dist != kInf; }
};

class Router {
  public:
    explicit Router(const Graph& g);

    SearchResult dijkstra(int s, int t, QueueKind q = QueueKind::kLazy);
    SearchResult astar(int s, int t, GreatCircleHeuristic& h, double weight = 1.0,
                       QueueKind q = QueueKind::kLazy);

    // Full single-source Dijkstra (no target); used by tests and for ranks.
    std::vector<Dist> distances_from(int s);

    // When enabled, the order in which nodes are settled is kept for the last query.
    void record_settled(bool on) { record_ = on; }
    const std::vector<int>& settled_order() const { return settled_order_; }

  private:
    template <class H>
    SearchResult run(int s, int t, H& h, double weight, QueueKind q);
    template <class H>
    void run_lazy(int s, int t, H& h, double weight, SearchStats& st);
    template <class H>
    void run_indexed(int s, int t, H& h, double weight, SearchStats& st);

    // Per-node state is reset lazily: a node's g/parent are valid only if
    // touched_[v] == epoch_. This makes each query O(work done), not O(n).
    void begin_query();
    bool touched(int v) const { return touched_[v] == epoch_; }
    Dist g(int v) const { return touched(v) ? g_[v] : kInf; }
    void set_g(int v, Dist d, int parent) {
        touched_[v] = epoch_;
        g_[v] = d;
        parent_[v] = parent;
    }
    bool closed(int v) const { return closed_[v] == epoch_; }

    const Graph& graph_;
    std::vector<Dist> g_;
    std::vector<int> parent_;
    std::vector<std::uint32_t> touched_, closed_;
    std::uint32_t epoch_ = 0;
    IndexedHeap heap_;
    bool record_ = false;
    std::vector<int> settled_order_;
};

// Sum of arc weights along `path`, or kInf if some consecutive pair is not an arc.
Dist path_cost(const Graph& g, const std::vector<int>& path);

}  // namespace nav
