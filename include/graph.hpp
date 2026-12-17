// Road network stored as a directed graph in compressed sparse row (CSR) form.
//
// Nodes are intersections, arcs are road pieces between two intersections. Arc i leaves
// node u when first_out[u] <= i < first_out[u + 1]; it goes to head[i] and costs weight[i].
#pragma once

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace nav {

using Weight = std::uint32_t;  // metres or deciseconds, always >= 1
using Dist = std::uint64_t;    // sum of weights along a path
constexpr Dist kInf = UINT64_MAX;

struct Arc {
    int from, to;
    Weight w;
};

class Graph {
  public:
    Graph() = default;

    // Builds the CSR arrays from an arc list (counting sort by tail: O(n + m)).
    Graph(int n, const std::vector<Arc>& arcs, std::vector<double> lat = {},
          std::vector<double> lon = {});

    // Loads a DIMACS shortest-path graph (.gr) and, optionally, its coordinates (.co).
    static Graph load_dimacs(const std::string& gr_path, const std::string& co_path = "");

    int num_nodes() const { return n_; }
    std::size_t num_arcs() const { return head_.size(); }
    bool has_coords() const { return !lat_.empty(); }

    int out_begin(int u) const { return first_out_[u]; }
    int out_end(int u) const { return first_out_[u + 1]; }
    int head(int i) const { return head_[i]; }
    Weight weight(int i) const { return weight_[i]; }

    double lat(int u) const { return lat_[u]; }
    double lon(int u) const { return lon_[u]; }

    // Index of the node closest to (lat, lon) by great-circle distance; O(n) scan.
    int nearest_node(double lat, double lon) const;

    // Weight of the cheapest arc u -> v, or 0 if there is none. Used to validate paths.
    Weight arc_weight(int u, int v) const;

  private:
    int n_ = 0;
    std::vector<int> first_out_;
    std::vector<int> head_;
    std::vector<Weight> weight_;
    std::vector<double> lat_, lon_;
};

// Great-circle distance in metres between two (lat, lon) points given in degrees.
inline double haversine_m(double lat1, double lon1, double lat2, double lon2) {
    constexpr double kR = 6371008.8;
    constexpr double kDeg = M_PI / 180.0;
    const double p1 = lat1 * kDeg, p2 = lat2 * kDeg;
    const double dp = p2 - p1, dl = (lon2 - lon1) * kDeg;
    const double a = std::sin(dp / 2) * std::sin(dp / 2) +
                     std::cos(p1) * std::cos(p2) * std::sin(dl / 2) * std::sin(dl / 2);
    return 2 * kR * std::asin(std::sqrt(std::fmin(1.0, a)));
}

}  // namespace nav
