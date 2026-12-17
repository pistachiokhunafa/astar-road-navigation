// Route between two points and compare Dijkstra with A*.
//
//   ./build/route --graph data/delhi --metric distance
//       --from 28.5450,77.1926 --to 28.6129,77.2295 [--explored out.csv] [--geojson out.geojson]
#include <chrono>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>

#include "graph.hpp"
#include "search.hpp"

using namespace nav;

static void usage() {
    std::fprintf(stderr,
                 "usage: route --graph BASE [--metric distance|time] --from LAT,LON --to LAT,LON\n"
                 "             [--explored FILE.csv] [--geojson FILE.geojson]\n");
    std::exit(2);
}

static std::pair<double, double> parse_point(const std::string& s) {
    const auto comma = s.find(',');
    if (comma == std::string::npos) usage();
    return {std::stod(s.substr(0, comma)), std::stod(s.substr(comma + 1))};
}

int main(int argc, char** argv) {
    std::string base, metric = "distance", from, to, explored, geojson;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string k = argv[i], v = argv[i + 1];
        if (k == "--graph") base = v;
        else if (k == "--metric") metric = v;
        else if (k == "--from") from = v;
        else if (k == "--to") to = v;
        else if (k == "--explored") explored = v;
        else if (k == "--geojson") geojson = v;
        else usage();
    }
    if (base.empty() || from.empty() || to.empty()) usage();
    if (metric != "distance" && metric != "time") usage();
    const bool is_time = metric == "time";

    Graph g = Graph::load_dimacs(base + (is_time ? ".t.gr" : ".d.gr"), base + ".co");
    GreatCircleHeuristic h(g, GreatCircleHeuristic::calibrate(g));
    const auto [slat, slon] = parse_point(from);
    const auto [tlat, tlon] = parse_point(to);
    const int s = g.nearest_node(slat, slon), t = g.nearest_node(tlat, tlon);
    std::printf("graph: %d nodes, %zu arcs; heuristic scale %.5f\n", g.num_nodes(), g.num_arcs(),
                h.scale());
    std::printf("source node %d, target node %d, straight line %.2f km\n", s, t,
                haversine_m(g.lat(s), g.lon(s), g.lat(t), g.lon(t)) / 1000);

    Router r(g);
    r.record_settled(!explored.empty());
    std::ofstream ex;
    if (!explored.empty()) {
        ex.open(explored);
        ex << "algo,order,lat,lon\n";
    }

    SearchResult best;
    for (const char* algo : {"dijkstra", "astar"}) {
        const auto t0 = std::chrono::steady_clock::now();
        SearchResult res = std::string(algo) == "dijkstra" ? r.dijkstra(s, t) : r.astar(s, t, h);
        const double ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (!res.found()) {
            std::printf("%-8s no route\n", algo);
            continue;
        }
        const double cost = is_time ? res.dist / 600.0 : res.dist / 1000.0;
        std::printf("%-8s %8.2f %s  settled %7zu  pushes %7zu  %7.2f ms\n", algo, cost,
                    is_time ? "min" : "km ", res.stats.settled, res.stats.pushes, ms);
        if (ex) {
            const auto& order = r.settled_order();
            for (std::size_t i = 0; i < order.size(); ++i)
                ex << algo << ',' << i << ',' << g.lat(order[i]) << ',' << g.lon(order[i]) << '\n';
        }
        best = res;
    }

    if (!geojson.empty() && best.found()) {
        std::ofstream out(geojson);
        out << "{\"type\":\"Feature\",\"properties\":{\"cost\":" << best.dist
            << "},\"geometry\":{\"type\":\"LineString\",\"coordinates\":[";
        for (std::size_t i = 0; i < best.path.size(); ++i)
            out << (i ? "," : "") << '[' << g.lon(best.path[i]) << ',' << g.lat(best.path[i]) << ']';
        out << "]}}\n";
    }
    return 0;
}
