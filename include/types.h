#pragma once
#include <vector>
#include <string>
#include <limits>
#include <cmath>
#include <algorithm>
#include <random>
#include <numeric>
#include <iostream>
#include <fstream>
#include <sstream>
#include <set>
#include <map>
#include <cassert>
#include <chrono>
#include <functional>

// ============================================================
// 3P-GMS-ILS for VRPD-RS-TW
// Three-Phase Granular Multi-Start Iterated Local Search
// for Vehicle Routing Problem with Drones, Robot Stations,
// and Time Windows
// ============================================================

constexpr double INF = 1e18;
constexpr double EPS = 1e-9;

// ---------- Paper parameters (Section 6) ----------
constexpr int R_MAX = 25;           // multi-start restarts
constexpr double BETA = 3.0;       // granularity sparsification parameter
constexpr double DRONE_SPEED = 8.33;   // m/s
constexpr double DRONE_ENDURANCE_KJ = 600.0; // KJ
constexpr double ROBOT_ENDURANCE_S = 3600.0; // seconds
constexpr double ROBOT_SERVICE_TIME = 40.0;  // seconds
constexpr double TRUCK_SERVICE_TIME = 30.0;  // seconds
constexpr double DRIVER_WAGE = 30.0;         // EUR/hour
constexpr double TRUCK_COST_PER_KM = 0.25;  // EUR/km
constexpr double DRONE_COST_PER_KM = 1.00;  // EUR/km
constexpr double ROBOT_COST_PER_KM = 1.00;  // EUR/km
constexpr double TRUCK_SPEED = 10.0;        // m/s (default ~36km/h)
constexpr double ROBOT_SPEED = 2.0;         // m/s (default ~7.2km/h)

// ---------- Node types ----------
enum class NodeType {
    DEPOT = 0,
    CUSTOMER = 1,
    ROBOT_STATION = 2
};

// ---------- Delivery mode ----------
enum class DeliveryMode {
    TRUCK = 0,
    DRONE = 1,
    ROBOT = 2
};

// ---------- Node ----------
struct Node {
    int id;
    NodeType type;
    double x, y;
    double demand;         // parcel weight
    double tw_early;       // time window start
    double tw_late;        // time window end
    double service_time;   // service duration at this node
    bool in_no_fly_zone;   // drone cannot serve this node
};

// ---------- Drone sortie ----------
struct DroneSortie {
    int launch_node;   // truck node index where drone launches
    int customer;      // customer served by drone
    int rendezvous;    // truck node index where drone returns
    double cost;
};

// ---------- Robot task ----------
struct RobotTask {
    int station_id;    // robot station node id
    int customer;      // customer served by robot
    double cost;
};

// ---------- Truck route ----------
struct TruckRoute {
    std::vector<int> nodes;            // node ids in visit order (starts/ends at depot)
    std::vector<DroneSortie> drone_sorties;
    std::vector<RobotTask> robot_tasks;
    std::vector<double> arrival_times;
    std::vector<double> departure_times;
};

// ---------- Solution ----------
struct Solution {
    std::vector<TruckRoute> routes;
    double total_cost;
    double makespan;

    Solution() : total_cost(INF), makespan(INF) {}

    bool operator<(const Solution& o) const {
        if (std::abs(total_cost - o.total_cost) > EPS)
            return total_cost < o.total_cost;
        return makespan < o.makespan;
    }
};

// ---------- Problem instance ----------
struct Instance {
    int n_customers;
    int n_stations;
    int n_nodes;      // depot(1) + customers + stations
    int depot_id;
    double truck_capacity;

    std::vector<Node> nodes;

    // Distance/time matrices
    std::vector<std::vector<double>> dist;         // Euclidean distance
    std::vector<std::vector<double>> truck_time;   // truck travel time
    std::vector<std::vector<double>> drone_time;   // drone travel time
    std::vector<std::vector<double>> robot_time;   // robot travel time

    // No-fly zone polygons (simplified: set of customer ids in NFZ)
    std::set<int> no_fly_customers;

    // Which nodes are robot stations
    std::set<int> station_ids;

    // Customer ids
    std::vector<int> customer_ids;

    void compute_matrices() {
        int n = (int)nodes.size();
        dist.assign(n, std::vector<double>(n, 0.0));
        truck_time.assign(n, std::vector<double>(n, 0.0));
        drone_time.assign(n, std::vector<double>(n, 0.0));
        robot_time.assign(n, std::vector<double>(n, 0.0));
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                double dx = nodes[i].x - nodes[j].x;
                double dy = nodes[i].y - nodes[j].y;
                dist[i][j] = std::sqrt(dx * dx + dy * dy);
                truck_time[i][j] = dist[i][j] / TRUCK_SPEED;
                drone_time[i][j] = dist[i][j] / DRONE_SPEED;
                robot_time[i][j] = dist[i][j] / ROBOT_SPEED;
            }
        }
    }
};

// ---------- Granular arc set ----------
struct GranularArcSet {
    // arcs[i] = set of nodes j such that arc (i,j) is in the granular set
    std::vector<std::set<int>> arcs;
    double threshold;

    void build(const Instance& inst, const Solution& sol, double beta) {
        int n = inst.n_nodes;
        // Compute average arc cost from current solution
        double total_arc_cost = 0.0;
        int arc_count = 0;
        for (auto& route : sol.routes) {
            for (int k = 0; k + 1 < (int)route.nodes.size(); k++) {
                int u = route.nodes[k], v = route.nodes[k + 1];
                total_arc_cost += inst.dist[u][v] * TRUCK_COST_PER_KM / 1000.0;
                arc_count++;
            }
        }
        double avg_cost = (arc_count > 0) ? total_arc_cost / arc_count : 1.0;
        threshold = beta * avg_cost;

        arcs.assign(n, std::set<int>());
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                if (i == j) continue;
                double c = inst.dist[i][j] * TRUCK_COST_PER_KM / 1000.0;
                if (c <= threshold) {
                    arcs[i].insert(j);
                }
            }
        }
        // Always include arcs from current solution
        for (auto& route : sol.routes) {
            for (int k = 0; k + 1 < (int)route.nodes.size(); k++) {
                int u = route.nodes[k], v = route.nodes[k + 1];
                arcs[u].insert(v);
                arcs[v].insert(u);
            }
        }
    }

    bool contains(int i, int j) const {
        if (i < 0 || i >= (int)arcs.size()) return false;
        return arcs[i].count(j) > 0;
    }
};

// Global RNG
inline std::mt19937& get_rng() {
    static std::mt19937 rng(42);
    return rng;
}
