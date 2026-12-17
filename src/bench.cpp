// Benchmark Dijkstra against A* (and weighted A*) on random source-target pairs.
//
//   ./build/bench --graph data/delhi --metric distance --queries 1000 --seed 42
//                 --out results/bench_distance.csv
//
// Every configuration answers the same queries in the same order. Each A* (w = 1) answer
// is checked against Dijkstra; the program aborts if any cost differs.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "graph.hpp"
#include "search.hpp"

using namespace nav;

struct Config {
    const char* name;
    bool astar;
    double weight;
    QueueKind queue;
};

int main(int argc, char** argv) {
    std::string base, metric = "distance", out = "bench.csv";
    int queries = 1000, warmup = 50;
    unsigned seed = 42;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string k = argv[i], v = argv[i + 1];
        if (k == "--graph") base = v;
        else if (k == "--metric") metric = v;
        else if (k == "--queries") queries = std::stoi(v);
        else if (k == "--seed") seed = static_cast<unsigned>(std::stoul(v));
        else if (k == "--out") out = v;
        else if (k == "--warmup") warmup = std::stoi(v);
        else {
            std::fprintf(stderr, "unknown option %s\n", k.c_str());
            return 2;
        }
    }
    if (base.empty()) {
        std::fprintf(stderr, "usage: bench --graph BASE [--metric distance|time] [--queries N]\n");
        return 2;
    }
    const bool is_time = metric == "time";
    Graph g = Graph::load_dimacs(base + (is_time ? ".t.gr" : ".d.gr"), base + ".co");
    GreatCircleHeuristic h(g, GreatCircleHeuristic::calibrate(g));
    Router r(g);
    std::fprintf(stderr, "%s: %d nodes, %zu arcs, heuristic scale %.6f\n", metric.c_str(),
                 g.num_nodes(), g.num_arcs(), h.scale());

    const std::vector<Config> configs = {
        {"dijkstra", false, 1.0, QueueKind::kLazy},   {"dijkstra", false, 1.0, QueueKind::kIndexed},
        {"astar", true, 1.0, QueueKind::kLazy},       {"astar", true, 1.0, QueueKind::kIndexed},
        {"astar", true, 1.1, QueueKind::kLazy},       {"astar", true, 1.25, QueueKind::kLazy},
        {"astar", true, 1.5, QueueKind::kLazy},       {"astar", true, 2.0, QueueKind::kLazy},
    };

    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> pick(0, g.num_nodes() - 1);
    std::vector<std::pair<int, int>> pairs(queries + warmup);
    for (auto& p : pairs) p = {pick(rng), pick(rng)};

    for (int i = 0; i < warmup; ++i) {  // touch memory and caches before timing
        r.dijkstra(pairs[i].first, pairs[i].second);
        r.astar(pairs[i].first, pairs[i].second, h);
    }

    std::ofstream csv(out);
    csv << "query,source,target,crow_m,algo,queue,weight,cost,settled,pushes,stale_pops,"
           "decrease_keys,relaxations,max_queue,ms\n";
    for (int q = 0; q < queries; ++q) {
        const auto [s, t] = pairs[warmup + q];
        const double crow = haversine_m(g.lat(s), g.lon(s), g.lat(t), g.lon(t));
        Dist optimal = kInf;
        for (const Config& c : configs) {
            const auto t0 = std::chrono::steady_clock::now();
            SearchResult res = c.astar ? r.astar(s, t, h, c.weight, c.queue) : r.dijkstra(s, t, c.queue);
            const double ms =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            if (!c.astar && c.queue == QueueKind::kLazy) optimal = res.dist;
            if (c.weight == 1.0 && res.dist != optimal) {
                std::fprintf(stderr, "MISMATCH on query %d: %s cost %llu vs Dijkstra %llu\n", q, c.name,
                             (unsigned long long)res.dist, (unsigned long long)optimal);
                return 1;
            }
            const auto& st = res.stats;
            csv << q << ',' << s << ',' << t << ',' << crow << ',' << c.name << ','
                << (c.queue == QueueKind::kLazy ? "lazy" : "indexed") << ',' << c.weight << ','
                << res.dist << ',' << st.settled << ',' << st.pushes << ',' << st.stale_pops << ','
                << st.decrease_keys << ',' << st.relaxations << ',' << st.max_queue << ',' << ms << '\n';
        }
        if ((q + 1) % 100 == 0) std::fprintf(stderr, "  %d/%d queries\n", q + 1, queries);
    }
    std::fprintf(stderr, "wrote %s\n", out.c_str());
    return 0;
}
