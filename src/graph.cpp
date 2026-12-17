#include "graph.hpp"

#include <fstream>
#include <limits>
#include <sstream>

namespace nav {

Graph::Graph(int n, const std::vector<Arc>& arcs, std::vector<double> lat, std::vector<double> lon)
    : n_(n), lat_(std::move(lat)), lon_(std::move(lon)) {
    if (!lat_.empty() && (static_cast<int>(lat_.size()) != n || lon_.size() != lat_.size()))
        throw std::invalid_argument("coordinate arrays must have one entry per node");
    first_out_.assign(n + 1, 0);
    for (const Arc& a : arcs) {
        if (a.from < 0 || a.from >= n || a.to < 0 || a.to >= n)
            throw std::invalid_argument("arc endpoint out of range");
        if (a.w == 0) throw std::invalid_argument("arc weights must be positive");
        ++first_out_[a.from + 1];
    }
    for (int u = 0; u < n; ++u) first_out_[u + 1] += first_out_[u];
    head_.resize(arcs.size());
    weight_.resize(arcs.size());
    std::vector<int> next(first_out_.begin(), first_out_.end() - 1);
    for (const Arc& a : arcs) {
        const int slot = next[a.from]++;
        head_[slot] = a.to;
        weight_[slot] = a.w;
    }
}

Graph Graph::load_dimacs(const std::string& gr_path, const std::string& co_path) {
    std::ifstream gr(gr_path);
    if (!gr) throw std::runtime_error("cannot open " + gr_path);
    int n = -1;
    std::vector<Arc> arcs;
    std::string line;
    while (std::getline(gr, line)) {
        if (line.empty() || line[0] == 'c') continue;
        std::istringstream in(line);
        char tag;
        in >> tag;
        if (tag == 'p') {
            std::string sp;
            std::size_t m;
            in >> sp >> n >> m;
            arcs.reserve(m);
        } else if (tag == 'a') {
            long u, v, w;
            in >> u >> v >> w;
            if (w <= 0 || w > std::numeric_limits<Weight>::max())
                throw std::runtime_error("bad weight in " + gr_path + ": " + line);
            arcs.push_back({static_cast<int>(u - 1), static_cast<int>(v - 1), static_cast<Weight>(w)});
        }
    }
    if (n < 0) throw std::runtime_error("missing problem line in " + gr_path);

    std::vector<double> lat, lon;
    if (!co_path.empty()) {
        std::ifstream co(co_path);
        if (!co) throw std::runtime_error("cannot open " + co_path);
        lat.assign(n, 0.0);
        lon.assign(n, 0.0);
        while (std::getline(co, line)) {
            if (line.empty() || line[0] != 'v') continue;
            std::istringstream in(line);
            char tag;
            long id, x, y;
            in >> tag >> id >> x >> y;
            if (id < 1 || id > n) throw std::runtime_error("bad node id in " + co_path);
            lon[id - 1] = x / 1e6;
            lat[id - 1] = y / 1e6;
        }
    }
    return Graph(n, arcs, std::move(lat), std::move(lon));
}

int Graph::nearest_node(double qlat, double qlon) const {
    if (!has_coords()) throw std::logic_error("graph has no coordinates");
    int best = -1;
    double best_d = std::numeric_limits<double>::infinity();
    for (int u = 0; u < n_; ++u) {
        const double d = haversine_m(qlat, qlon, lat_[u], lon_[u]);
        if (d < best_d) best_d = d, best = u;
    }
    return best;
}

Weight Graph::arc_weight(int u, int v) const {
    Weight best = 0;
    for (int i = out_begin(u); i < out_end(u); ++i)
        if (head_[i] == v && (best == 0 || weight_[i] < best)) best = weight_[i];
    return best;
}

}  // namespace nav
