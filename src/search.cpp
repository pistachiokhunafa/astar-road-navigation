#include "search.hpp"

#include <algorithm>
#include <limits>
#include <queue>

namespace nav {

double GreatCircleHeuristic::calibrate(const Graph& g) {
    double scale = std::numeric_limits<double>::infinity();
    for (int u = 0; u < g.num_nodes(); ++u) {
        for (int i = g.out_begin(u); i < g.out_end(u); ++i) {
            const int v = g.head(i);
            const double d = haversine_m(g.lat(u), g.lon(u), g.lat(v), g.lon(v));
            if (d > 0) scale = std::min(scale, g.weight(i) / d);
        }
    }
    if (!std::isfinite(scale)) return 0.0;
    // Leave a hair of slack for floating-point error so h stays a strict lower bound.
    return scale * (1.0 - 1e-9);
}

Router::Router(const Graph& g)
    : graph_(g),
      g_(g.num_nodes(), kInf),
      parent_(g.num_nodes(), -1),
      touched_(g.num_nodes(), 0),
      closed_(g.num_nodes(), 0),
      heap_(g.num_nodes()) {}

void Router::begin_query() {
    if (++epoch_ == 0) {  // wrapped around after 2^32 queries: reset for real
        std::fill(touched_.begin(), touched_.end(), 0);
        std::fill(closed_.begin(), closed_.end(), 0);
        epoch_ = 1;
    }
    settled_order_.clear();
}

namespace {
struct LazyEntry {
    double f;
    Dist g;
    int v;
};
struct LazyCmp {  // priority_queue is a max-heap: "a < b" means a has lower priority
    bool operator()(const LazyEntry& a, const LazyEntry& b) const {
        if (a.f != b.f) return a.f > b.f;
        return a.g < b.g;  // on equal f prefer the larger g (deeper node)
    }
};
}  // namespace

template <class H>
void Router::run_lazy(int s, int t, H& h, double weight, SearchStats& st) {
    std::priority_queue<LazyEntry, std::vector<LazyEntry>, LazyCmp> pq;
    set_g(s, 0, -1);
    pq.push({weight * h(s), 0, s});
    st.pushes = 1;
    while (!pq.empty()) {
        st.max_queue = std::max(st.max_queue, pq.size());
        const LazyEntry e = pq.top();
        pq.pop();
        if (closed(e.v) || e.g != g_[e.v]) {  // an older, worse copy of a settled node
            ++st.stale_pops;
            continue;
        }
        const int u = e.v;
        closed_[u] = epoch_;
        ++st.settled;
        if (record_) settled_order_.push_back(u);
        if (u == t) return;
        for (int i = graph_.out_begin(u); i < graph_.out_end(u); ++i) {
            const int v = graph_.head(i);
            ++st.relaxations;
            if (closed(v)) continue;
            const Dist nd = e.g + graph_.weight(i);
            if (nd < g(v)) {
                set_g(v, nd, u);
                pq.push({static_cast<double>(nd) + weight * h(v), nd, v});
                ++st.pushes;
            }
        }
    }
}

template <class H>
void Router::run_indexed(int s, int t, H& h, double weight, SearchStats& st) {
    heap_.clear();
    set_g(s, 0, -1);
    heap_.push_or_decrease(s, {weight * h(s), 0.0});
    st.pushes = 1;
    while (!heap_.empty()) {
        st.max_queue = std::max(st.max_queue, heap_.size());
        const int u = heap_.pop();
        closed_[u] = epoch_;
        ++st.settled;
        if (record_) settled_order_.push_back(u);
        if (u == t) break;
        const Dist gu = g_[u];
        for (int i = graph_.out_begin(u); i < graph_.out_end(u); ++i) {
            const int v = graph_.head(i);
            ++st.relaxations;
            if (closed(v)) continue;
            const Dist nd = gu + graph_.weight(i);
            if (nd < g(v)) {
                set_g(v, nd, u);
                const double f = static_cast<double>(nd) + weight * h(v);
                if (heap_.push_or_decrease(v, {f, static_cast<double>(nd)}))
                    ++st.decrease_keys;
                else
                    ++st.pushes;
            }
        }
    }
    heap_.clear();
}

template <class H>
SearchResult Router::run(int s, int t, H& h, double weight, QueueKind q) {
    begin_query();
    h.set_target(t);
    SearchResult r;
    if (q == QueueKind::kLazy)
        run_lazy(s, t, h, weight, r.stats);
    else
        run_indexed(s, t, h, weight, r.stats);
    if (t >= 0 && closed(t)) {
        r.dist = g_[t];
        for (int v = t; v != -1; v = parent_[v]) r.path.push_back(v);
        std::reverse(r.path.begin(), r.path.end());
    }
    return r;
}

SearchResult Router::dijkstra(int s, int t, QueueKind q) {
    ZeroHeuristic h;
    return run(s, t, h, 1.0, q);
}

SearchResult Router::astar(int s, int t, GreatCircleHeuristic& h, double weight, QueueKind q) {
    return run(s, t, h, weight, q);
}

std::vector<Dist> Router::distances_from(int s) {
    ZeroHeuristic h;
    run(s, -1, h, 1.0, QueueKind::kLazy);
    std::vector<Dist> d(graph_.num_nodes(), kInf);
    for (int v = 0; v < graph_.num_nodes(); ++v)
        if (closed(v)) d[v] = g_[v];
    return d;
}

Dist path_cost(const Graph& g, const std::vector<int>& path) {
    Dist total = 0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const Weight w = g.arc_weight(path[i - 1], path[i]);
        if (w == 0) return kInf;
        total += w;
    }
    return total;
}

}  // namespace nav
