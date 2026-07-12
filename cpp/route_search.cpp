// Shortest-path route search for road graph benchmarking (Dijkstra + A*).
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <queue>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

struct Node {
    int id;
    double lat;
    double lon;
};

struct Edge {
    int to;
    double weight_m;
};

static double haversine_m(double lat1, double lon1, double lat2, double lon2) {
    constexpr double R = 6371000.0;
    const double p1 = lat1 * M_PI / 180.0;
    const double p2 = lat2 * M_PI / 180.0;
    const double dlat = (lat2 - lat1) * M_PI / 180.0;
    const double dlon = (lon2 - lon1) * M_PI / 180.0;
    const double a = std::sin(dlat / 2) * std::sin(dlat / 2) +
                     std::cos(p1) * std::cos(p2) * std::sin(dlon / 2) * std::sin(dlon / 2);
    return 2.0 * R * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));
}

static std::vector<std::string> split(const std::string& line, char delim) {
    std::vector<std::string> parts;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, delim)) {
        parts.push_back(item);
    }
    return parts;
}

static bool load_graph(const std::string& path,
                       std::unordered_map<int, Node>& nodes,
                       std::unordered_map<int, std::vector<Edge>>& adj) {
    std::ifstream in(path);
    if (!in) {
        return false;
    }
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        auto parts = split(line, ',');
        if (parts[0] == "NODE" && parts.size() >= 4) {
            nodes[std::stoi(parts[1])] = {std::stoi(parts[1]), std::stod(parts[2]), std::stod(parts[3])};
        } else if (parts[0] == "EDGE" && parts.size() >= 4) {
            int from = std::stoi(parts[1]);
            int to = std::stoi(parts[2]);
            double weight = std::stod(parts[3]);
            adj[from].push_back({to, weight});
            adj[to].push_back({from, weight});
        }
    }
    return !nodes.empty();
}

static std::vector<int> dijkstra(const std::unordered_map<int, std::vector<Edge>>& adj,
                                 int start, int goal) {
    const double INF = std::numeric_limits<double>::infinity();
    std::unordered_map<int, double> dist;
    std::unordered_map<int, int> prev;
    using Item = std::pair<double, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pq;

    for (const auto& kv : adj) {
        dist[kv.first] = INF;
    }
    dist[start] = 0.0;
    pq.push({0.0, start});

    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();
        if (d > dist[u]) {
            continue;
        }
        if (u == goal) {
            break;
        }
        for (const auto& e : adj.at(u)) {
            double nd = d + e.weight_m;
            if (nd < dist[e.to]) {
                dist[e.to] = nd;
                prev[e.to] = u;
                pq.push({nd, e.to});
            }
        }
    }

    std::vector<int> path;
    if (!prev.count(goal) && start != goal) {
        return path;
    }
    for (int at = goal;; at = prev[at]) {
        path.push_back(at);
        if (at == start) {
            break;
        }
    }
    std::reverse(path.begin(), path.end());
    return path;
}

static double heuristic_m(const Node& a, const Node& b) {
    return haversine_m(a.lat, a.lon, b.lat, b.lon);
}

static std::vector<int> astar(const std::unordered_map<int, Node>& nodes,
                              const std::unordered_map<int, std::vector<Edge>>& adj,
                              int start, int goal) {
    const double INF = std::numeric_limits<double>::infinity();
    std::unordered_map<int, double> g;
    std::unordered_map<int, int> prev;
    using Item = std::pair<double, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;

    for (const auto& kv : nodes) {
        g[kv.first] = INF;
    }
    g[start] = 0.0;
    open.push({heuristic_m(nodes.at(start), nodes.at(goal)), start});

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();
        if (u == goal) {
            break;
        }
        for (const auto& e : adj.at(u)) {
            double tentative = g[u] + e.weight_m;
            if (tentative < g[e.to]) {
                g[e.to] = tentative;
                prev[e.to] = u;
                double fscore = tentative + heuristic_m(nodes.at(e.to), nodes.at(goal));
                open.push({fscore, e.to});
            }
        }
    }

    std::vector<int> path;
    if (!prev.count(goal) && start != goal) {
        return path;
    }
    for (int at = goal;; at = prev[at]) {
        path.push_back(at);
        if (at == start) {
            break;
        }
    }
    std::reverse(path.begin(), path.end());
    return path;
}

static double path_length_m(const std::unordered_map<int, Node>& nodes, const std::vector<int>& path) {
    double total = 0.0;
    for (size_t i = 1; i < path.size(); ++i) {
        const Node& a = nodes.at(path[i - 1]);
        const Node& b = nodes.at(path[i]);
        total += haversine_m(a.lat, a.lon, b.lat, b.lon);
    }
    return total;
}

int main(int argc, char** argv) {
    if (argc < 4) {
        std::cerr << "Usage: route_search <graph.csv> <start_node> <goal_node>\n";
        return 1;
    }

    std::unordered_map<int, Node> nodes;
    std::unordered_map<int, std::vector<Edge>> adj;
    if (!load_graph(argv[1], nodes, adj)) {
        std::cerr << "Failed to load graph: " << argv[1] << "\n";
        return 1;
    }

    int start = std::stoi(argv[2]);
    int goal = std::stoi(argv[3]);
    if (!nodes.count(start) || !nodes.count(goal)) {
        std::cerr << "Invalid start or goal node\n";
        return 1;
    }

    auto dijkstra_path = dijkstra(adj, start, goal);
    auto astar_path = astar(nodes, adj, start, goal);

    double dijkstra_len = path_length_m(nodes, dijkstra_path);
    double astar_len = path_length_m(nodes, astar_path);

    std::cout << "dijkstra_length_m=" << dijkstra_len << "\n";
    std::cout << "astar_length_m=" << astar_len << "\n";
    std::cout << "dijkstra_hops=" << dijkstra_path.size() << "\n";
    std::cout << "astar_hops=" << astar_path.size() << "\n";
    std::cout << "paths_equivalent=" << (dijkstra_len == astar_len ? "yes" : "no") << "\n";
    return 0;
}
