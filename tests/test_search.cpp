// Unit and randomised tests. No framework: each CHECK failure is reported and counted.
//
//   ./build/tests                  # synthetic tests only
//   ./build/tests data/delhi       # also checks heuristic consistency and A* == Dijkstra on the real map
#include <algorithm>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "graph.hpp"
#include "indexed_heap.hpp"
#include "search.hpp"

using namespace nav;

static int g_failures = 0, g_checks = 0;
#define CHECK(cond)                                                                  \
    do {                                                                             \
        ++g_checks;                                                                  \
        if (!(cond)) {                                                               \
            ++g_failures;                                                            \
            std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);     \
        }                                                                            \
    } while (0)

// Bellman-Ford: slow but obviously correct reference for single-source distances.
static std::vector<Dist> bellman_ford(int n, const std::vector<Arc>& arcs, int s) {
    std::vector<Dist> d(n, kInf);
    d[s] = 0;
    for (int it = 0; it < n - 1; ++it) {
        bool changed = false;
        for (const Arc& a : arcs)
            if (d[a.from] != kInf && d[a.from] + a.w < d[a.to]) d[a.to] = d[a.from] + a.w, changed = true;
        if (!changed) break;
    }
    return d;
}

// Random geometric graph around Delhi: arcs to k nearest neighbours, weight = ceil(length * detour).
struct RandomGraph {
    Graph g;
    std::vector<Arc> arcs;
};
static RandomGraph random_graph(int n, int k, double oneway_p, std::mt19937& rng) {
    std::uniform_real_distribution<double> ulat(28.50, 28.56), ulon(77.10, 77.16), u01(0, 1),
        detour(1.0, 1.6);
    std::vector<double> lat(n), lon(n);
    for (int i = 0; i < n; ++i) lat[i] = ulat(rng), lon[i] = ulon(rng);
    std::vector<Arc> arcs;
    for (int u = 0; u < n; ++u) {
        std::vector<std::pair<double, int>> near;
        for (int v = 0; v < n; ++v)
            if (v != u) near.push_back({haversine_m(lat[u], lon[u], lat[v], lon[v]), v});
        std::partial_sort(near.begin(), near.begin() + std::min(k, n - 1), near.end());
        for (int j = 0; j < std::min(k, n - 1); ++j) {
            const Weight w = static_cast<Weight>(std::ceil(near[j].first * detour(rng))) + 1;
            arcs.push_back({u, near[j].second, w});
            if (u01(rng) > oneway_p) arcs.push_back({near[j].second, u, w});
        }
    }
    return {Graph(n, arcs, lat, lon), arcs};
}

static void test_indexed_heap() {
    std::mt19937 rng(7);
    IndexedHeap h(1000);
    std::vector<double> key(1000, 1e18);
    std::uniform_real_distribution<double> u(0, 1000);
    for (int round = 0; round < 5000; ++round) {
        const int v = rng() % 1000;
        const double k = u(rng);
        h.push_or_decrease(v, {k, 0});
        key[v] = std::min(key[v], k);
    }
    double prev = -1;
    std::size_t popped = 0;
    while (!h.empty()) {
        const double k = h.top_key().primary;
        const int v = h.pop();
        CHECK(k == key[v]);
        CHECK(k >= prev);
        prev = k;
        ++popped;
    }
    CHECK(popped == static_cast<std::size_t>(std::count_if(key.begin(), key.end(), [](double k) { return k < 1e18; })));
}

static void test_small_handmade() {
    // 0 -> 1 -> 3 costs 2 + 2; 0 -> 2 -> 3 costs 1 + 5; 0 -> 3 directly costs 10.
    std::vector<Arc> arcs = {{0, 1, 2}, {1, 3, 2}, {0, 2, 1}, {2, 3, 5}, {0, 3, 10}};
    Graph g(5, arcs);  // node 4 is isolated
    Router r(g);
    for (QueueKind q : {QueueKind::kLazy, QueueKind::kIndexed}) {
        auto res = r.dijkstra(0, 3, q);
        CHECK(res.dist == 4);
        CHECK((res.path == std::vector<int>{0, 1, 3}));
        auto self = r.dijkstra(2, 2, q);
        CHECK(self.dist == 0 && self.path == std::vector<int>{2});
        auto none = r.dijkstra(0, 4, q);
        CHECK(!none.found() && none.path.empty());
        auto back = r.dijkstra(3, 0, q);  // arcs are directed
        CHECK(!back.found());
    }
}

static void test_random_against_bellman_ford() {
    std::mt19937 rng(2025);
    for (int trial = 0; trial < 40; ++trial) {
        const int n = 30 + trial * 3;
        auto rg = random_graph(n, 4, 0.3, rng);
        Router r(rg.g);
        GreatCircleHeuristic h(rg.g, GreatCircleHeuristic::calibrate(rg.g));
        CHECK(h.scale() >= 1.0 - 1e-6);  // weights >= straight-line length by construction
        for (int s = 0; s < n; s += 7) {
            auto ref = bellman_ford(n, rg.arcs, s);
            auto all = r.distances_from(s);
            CHECK(all == ref);
            for (int t = 0; t < n; t += 5) {
                for (QueueKind q : {QueueKind::kLazy, QueueKind::kIndexed}) {
                    auto d = r.dijkstra(s, t, q);
                    auto a = r.astar(s, t, h, 1.0, q);
                    CHECK(d.dist == ref[t]);
                    CHECK(a.dist == ref[t]);
                    if (ref[t] != kInf) {
                        CHECK(path_cost(rg.g, d.path) == ref[t]);
                        CHECK(path_cost(rg.g, a.path) == ref[t]);
                        CHECK(d.path.front() == s && d.path.back() == t);
                        CHECK(a.stats.settled <= d.stats.settled);
                    }
                    for (double w : {1.5, 2.0, 3.0}) {
                        auto wa = r.astar(s, t, h, w, q);
                        CHECK(wa.found() == (ref[t] != kInf));
                        if (wa.found()) {
                            CHECK(wa.dist >= ref[t]);
                            CHECK(static_cast<double>(wa.dist) <= w * ref[t] + 1e-9);
                            CHECK(path_cost(rg.g, wa.path) == wa.dist);
                        }
                    }
                }
            }
        }
    }
}

static void test_inadmissible_heuristic_can_fail() {
    // Shows why admissibility matters: with h scaled far above the true cost,
    // A* commits to the straight-looking route and returns a suboptimal path.
    std::mt19937 rng(11);
    auto rg = random_graph(300, 4, 0.0, rng);
    Router r(rg.g);
    GreatCircleHeuristic bad(rg.g, 50.0);
    int worse = 0;
    for (int s = 0; s < 300; s += 13)
        for (int t = 1; t < 300; t += 17) {
            const auto ref = r.dijkstra(s, t);
            const auto a = r.astar(s, t, bad);
            if (a.dist > ref.dist) ++worse;
        }
    CHECK(worse > 0);
}

static void test_real_map(const std::string& base) {
    std::printf("loading %s ...\n", base.c_str());
    for (const char* kind : {".d.gr", ".t.gr"}) {
        Graph g = Graph::load_dimacs(base + kind, base + ".co");
        GreatCircleHeuristic h(g, GreatCircleHeuristic::calibrate(g));
        // Consistency on every arc: h(u) <= w(u, v) + h(v) for every target. Using the triangle
        // inequality it suffices that scale * d(u, v) <= w(u, v), checked here directly.
        std::size_t bad = 0;
        for (int u = 0; u < g.num_nodes(); ++u)
            for (int i = g.out_begin(u); i < g.out_end(u); ++i)
                if (h.scale() * haversine_m(g.lat(u), g.lon(u), g.lat(g.head(i)), g.lon(g.head(i))) >
                    g.weight(i))
                    ++bad;
        CHECK(bad == 0);
        Router r(g);
        std::mt19937 rng(99);
        std::uniform_int_distribution<int> pick(0, g.num_nodes() - 1);
        for (int q = 0; q < 30; ++q) {
            const int s = pick(rng), t = pick(rng);
            const auto d = r.dijkstra(s, t);
            const auto a = r.astar(s, t, h);
            CHECK(d.found());  // the extractor keeps one strongly connected component
            CHECK(a.dist == d.dist);
            CHECK(path_cost(g, a.path) == a.dist);
            CHECK(a.stats.settled <= d.stats.settled);
        }
        std::printf("  %s: n=%d m=%zu scale=%.4f, 30 random queries checked\n", kind, g.num_nodes(),
                    g.num_arcs(), h.scale());
    }
}

int main(int argc, char** argv) {
    test_indexed_heap();
    test_small_handmade();
    test_random_against_bellman_ford();
    test_inadmissible_heuristic_can_fail();
    if (argc > 1) test_real_map(argv[1]);
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
