#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <queue>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

struct Stop {
    std::string id;
    std::string name;
    double lat{};
    double lon{};
};

struct Route {
    std::string id;
    std::string name;
};

struct RouteStop {
    std::string route_id;
    std::string stop_id;
    int sequence{};
};

struct NearbyStop {
    Stop stop;
    double walking_distance_m{};
};

struct Edge {
    std::string to_stop_id;
    std::string route_id;
    double distance_m{};
};

struct State {
    std::string stop_id;
    std::string current_route_id;
    int changes{};
    double bus_distance_m{};
    double source_walk_m{};
    std::vector<std::string> path_stop_ids;
    std::vector<std::string> path_route_ids;
};

struct CompareState {
    bool operator()(const State& a, const State& b) const {
        if (a.changes != b.changes) return a.changes > b.changes;

        // Public transport users normally prefer less walking.
        if (std::abs(a.source_walk_m - b.source_walk_m) > 0.001) {
            return a.source_walk_m > b.source_walk_m;
        }

        return a.bus_distance_m > b.bus_distance_m;
    }
};

struct RoutePlan {
    int bus_changes{};
    double total_distance_m{};
    double total_walking_m{};
    double bus_distance_m{};
    double source_walk_m{};
    double destination_walk_m{};
    std::vector<std::string> stop_ids;
    std::vector<std::string> route_ids;
};

static constexpr double EARTH_RADIUS_M = 6371000.0;
static constexpr int MAX_RESULTS = 5;

double degToRad(double deg) {
    return deg * M_PI / 180.0;
}

double haversineMeters(double lat1, double lon1, double lat2, double lon2) {
    const double dLat = degToRad(lat2 - lat1);
    const double dLon = degToRad(lon2 - lon1);

    const double rLat1 = degToRad(lat1);
    const double rLat2 = degToRad(lat2);

    const double a =
        std::sin(dLat / 2) * std::sin(dLat / 2) +
        std::cos(rLat1) * std::cos(rLat2) *
        std::sin(dLon / 2) * std::sin(dLon / 2);

    const double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a));
    return EARTH_RADIUS_M * c;
}

std::vector<std::string> splitCsvLine(const std::string& line) {
    std::vector<std::string> result;
    std::stringstream ss(line);
    std::string cell;

    while (std::getline(ss, cell, ',')) {
        result.push_back(cell);
    }

    return result;
}

std::vector<Stop> loadStops(const std::string& path) {
    std::ifstream file(path);
    std::vector<Stop> stops;

    if (!file) throw std::runtime_error("Cannot open " + path);

    std::string line;
    std::getline(file, line);

    while (std::getline(file, line)) {
        if (line.empty()) continue;

        auto cols = splitCsvLine(line);
        if (cols.size() < 4) continue;

        stops.push_back({cols[0], cols[1], std::stod(cols[2]), std::stod(cols[3])});
    }

    return stops;
}

std::unordered_map<std::string, Route> loadRoutes(const std::string& path) {
    std::ifstream file(path);
    std::unordered_map<std::string, Route> routes;

    if (!file) throw std::runtime_error("Cannot open " + path);

    std::string line;
    std::getline(file, line);

    while (std::getline(file, line)) {
        if (line.empty()) continue;

        auto cols = splitCsvLine(line);
        if (cols.size() < 2) continue;

        routes[cols[0]] = {cols[0], cols[1]};
    }

    return routes;
}

std::vector<RouteStop> loadRouteStops(const std::string& path) {
    std::ifstream file(path);
    std::vector<RouteStop> routeStops;

    if (!file) throw std::runtime_error("Cannot open " + path);

    std::string line;
    std::getline(file, line);

    while (std::getline(file, line)) {
        if (line.empty()) continue;

        auto cols = splitCsvLine(line);
        if (cols.size() < 3) continue;

        routeStops.push_back({cols[0], cols[1], std::stoi(cols[2])});
    }

    return routeStops;
}

std::vector<NearbyStop> findNearbyStops(
    const std::vector<Stop>& stops,
    double lat,
    double lon,
    double radiusMeters
) {
    std::vector<NearbyStop> nearby;

    for (const auto& stop : stops) {
        double dist = haversineMeters(lat, lon, stop.lat, stop.lon);
        if (dist <= radiusMeters) {
            nearby.push_back({stop, dist});
        }
    }

    std::sort(nearby.begin(), nearby.end(),
        [](const NearbyStop& a, const NearbyStop& b) {
            return a.walking_distance_m < b.walking_distance_m;
        });

    return nearby;
}

std::unordered_map<std::string, Stop> buildStopMap(const std::vector<Stop>& stops) {
    std::unordered_map<std::string, Stop> stopMap;
    for (const auto& stop : stops) stopMap[stop.id] = stop;
    return stopMap;
}

std::unordered_map<std::string, std::vector<Edge>> buildGraph(
    std::vector<RouteStop> routeStops,
    const std::unordered_map<std::string, Stop>& stopMap
) {
    std::unordered_map<std::string, std::vector<RouteStop>> byRoute;
    for (const auto& rs : routeStops) {
        byRoute[rs.route_id].push_back(rs);
    }

    std::unordered_map<std::string, std::vector<Edge>> graph;

    for (auto& item : byRoute) {
        auto& stopsInRoute = item.second;

        std::sort(stopsInRoute.begin(), stopsInRoute.end(),
            [](const RouteStop& a, const RouteStop& b) {
                return a.sequence < b.sequence;
            });

        for (size_t i = 0; i + 1 < stopsInRoute.size(); ++i) {
            const auto& from = stopsInRoute[i];
            const auto& to = stopsInRoute[i + 1];

            auto fromIt = stopMap.find(from.stop_id);
            auto toIt = stopMap.find(to.stop_id);

            if (fromIt == stopMap.end() || toIt == stopMap.end()) continue;

            double dist = haversineMeters(
                fromIt->second.lat, fromIt->second.lon,
                toIt->second.lat, toIt->second.lon
            );

            graph[from.stop_id].push_back({to.stop_id, from.route_id, dist});

            // For demo data, allow reverse travel also.
            // For strict one-way routes, remove this line.
            graph[to.stop_id].push_back({from.stop_id, from.route_id, dist});
        }
    }

    return graph;
}

std::string bestKey(const std::string& stopId, const std::string& routeId) {
    return stopId + "|" + routeId;
}

std::vector<RoutePlan> findBestPlans(
    const std::vector<NearbyStop>& sourceStops,
    const std::vector<NearbyStop>& destinationStops,
    const std::unordered_map<std::string, std::vector<Edge>>& graph
) {
    std::unordered_map<std::string, double> destinationWalkByStop;
    std::unordered_set<std::string> destinationStopIds;

    for (const auto& ns : destinationStops) {
        destinationWalkByStop[ns.stop.id] = ns.walking_distance_m;
        destinationStopIds.insert(ns.stop.id);
    }

    std::priority_queue<State, std::vector<State>, CompareState> pq;

    for (const auto& source : sourceStops) {
        pq.push(State{
            source.stop.id,
            "",
            0,
            0.0,
            source.walking_distance_m,
            {source.stop.id},
            {}
        });
    }

    std::unordered_map<std::string, std::pair<int, double>> bestSeen;
    std::vector<RoutePlan> results;

    while (!pq.empty() && static_cast<int>(results.size()) < MAX_RESULTS) {
        State cur = pq.top();
        pq.pop();

        const double stateCost = cur.source_walk_m + cur.bus_distance_m;
        std::string key = bestKey(cur.stop_id, cur.current_route_id);

        auto seen = bestSeen.find(key);
        if (seen != bestSeen.end()) {
            if (seen->second.first < cur.changes) continue;
            if (seen->second.first == cur.changes && seen->second.second <= stateCost) continue;
        }
        bestSeen[key] = {cur.changes, stateCost};

        if (destinationStopIds.count(cur.stop_id)) {
            double destWalk = destinationWalkByStop[cur.stop_id];

            RoutePlan plan;
            plan.bus_changes = cur.current_route_id.empty() ? 0 : cur.changes;
            plan.source_walk_m = cur.source_walk_m;
            plan.destination_walk_m = destWalk;
            plan.total_walking_m = cur.source_walk_m + destWalk;
            plan.bus_distance_m = cur.bus_distance_m;
            plan.total_distance_m = plan.total_walking_m + plan.bus_distance_m;
            plan.stop_ids = cur.path_stop_ids;
            plan.route_ids = cur.path_route_ids;

            results.push_back(plan);
            continue;
        }

        auto edgeIt = graph.find(cur.stop_id);
        if (edgeIt == graph.end()) continue;

        for (const auto& edge : edgeIt->second) {
            int nextChanges = cur.changes;

            if (!cur.current_route_id.empty() && cur.current_route_id != edge.route_id) {
                nextChanges++;
            }

            State next = cur;
            next.stop_id = edge.to_stop_id;
            next.current_route_id = edge.route_id;
            next.changes = nextChanges;
            next.bus_distance_m += edge.distance_m;
            next.path_stop_ids.push_back(edge.to_stop_id);

            if (next.path_route_ids.empty() || next.path_route_ids.back() != edge.route_id) {
                next.path_route_ids.push_back(edge.route_id);
            }

            if (std::count(next.path_stop_ids.begin(), next.path_stop_ids.end(), edge.to_stop_id) > 2) {
                continue;
            }

            pq.push(next);
        }
    }

    std::sort(results.begin(), results.end(),
        [](const RoutePlan& a, const RoutePlan& b) {
            if (a.bus_changes != b.bus_changes) return a.bus_changes < b.bus_changes;

            if (std::abs(a.total_walking_m - b.total_walking_m) > 0.001) {
                return a.total_walking_m < b.total_walking_m;
            }

            return a.bus_distance_m < b.bus_distance_m;
        });

    return results;
}

void printNearbyStops(const std::string& title, const std::vector<NearbyStop>& stops) {
    std::cout << "\n" << title << ":\n";
    if (stops.empty()) {
        std::cout << "  None found.\n";
        return;
    }

    for (const auto& ns : stops) {
        std::cout << "  " << ns.stop.name
                  << " [" << ns.stop.id << "] - "
                  << ns.walking_distance_m << " m\n";
    }
}

int main(int argc, char* argv[]) {
    try {
        if (argc < 6) {
            std::cerr << "Usage:\n";
            std::cerr << "  " << argv[0]
                      << " <source_lat> <source_lon> <dest_lat> <dest_lon> <radius_meters>\n";
            std::cerr << "\nExample:\n";
            std::cerr << "  " << argv[0]
                      << " 10.817720 78.670644 10.862400 78.689600 1500\n";
            return 1;
        }

        const double sourceLat = std::stod(argv[1]);
        const double sourceLon = std::stod(argv[2]);
        const double destLat = std::stod(argv[3]);
        const double destLon = std::stod(argv[4]);
        const double radiusMeters = std::stod(argv[5]);

        const auto stops = loadStops("../data/stops.csv");
        const auto routes = loadRoutes("../data/routes.csv");
        const auto routeStops = loadRouteStops("../data/route_stops.csv");

        const auto stopMap = buildStopMap(stops);
        const auto graph = buildGraph(routeStops, stopMap);

        const auto sourceStops = findNearbyStops(stops, sourceLat, sourceLon, radiusMeters);
        const auto destinationStops = findNearbyStops(stops, destLat, destLon, radiusMeters);

        std::cout << std::fixed << std::setprecision(2);

        printNearbyStops("Nearby source stops", sourceStops);
        printNearbyStops("Nearby destination stops", destinationStops);

        if (sourceStops.empty() || destinationStops.empty()) {
            std::cout << "\nNo route possible because source or destination has no nearby stop.\n";
            return 0;
        }

        const auto plans = findBestPlans(sourceStops, destinationStops, graph);

        std::cout << "\nBest route plans:\n";

        if (plans.empty()) {
            std::cout << "  No connected route found.\n";
            return 0;
        }

        int rank = 1;
        for (const auto& plan : plans) {
            std::cout << "\nPlan " << rank++ << ":\n";
            std::cout << "  Bus changes: " << plan.bus_changes << "\n";
            std::cout << "  Total estimated distance: " << plan.total_distance_m << " m\n";
            std::cout << "  Total walking distance: " << plan.total_walking_m << " m\n";
            std::cout << "  Bus route distance: " << plan.bus_distance_m << " m\n";
            std::cout << "  Source walking distance: " << plan.source_walk_m << " m\n";
            std::cout << "  Destination walking distance: " << plan.destination_walk_m << " m\n";

            std::cout << "  Routes: ";
            for (size_t i = 0; i < plan.route_ids.size(); ++i) {
                const auto routeIt = routes.find(plan.route_ids[i]);
                if (i > 0) std::cout << " -> ";
                if (routeIt != routes.end()) {
                    std::cout << routeIt->second.name << " [" << routeIt->second.id << "]";
                } else {
                    std::cout << plan.route_ids[i];
                }
            }
            std::cout << "\n";

            std::cout << "  Stops: ";
            for (size_t i = 0; i < plan.stop_ids.size(); ++i) {
                auto stopIt = stopMap.find(plan.stop_ids[i]);
                if (i > 0) std::cout << " -> ";
                if (stopIt != stopMap.end()) {
                    std::cout << stopIt->second.name;
                } else {
                    std::cout << plan.stop_ids[i];
                }
            }
            std::cout << "\n";
        }

        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << "\n";
        return 1;
    }
}
