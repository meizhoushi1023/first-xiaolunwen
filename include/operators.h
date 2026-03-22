#pragma once
#include "types.h"
#include "timing.h"

// ============================================================
// Neighborhood Operators
// 8 Intensification operators (Section 4.3)
// 6 Diversification/shaking operators
// All use first-improvement strategy
// ============================================================

inline Solution copy_solution(const Solution& s) { return s; }

// ==================== INTENSIFICATION OPERATORS ====================

// 1. 2-opt: Reverse a segment in truck route
inline bool op_2opt(const Instance& inst, Solution& sol, const GranularArcSet& ag) {
    for (auto& route : sol.routes) {
        int n = (int)route.nodes.size();
        for (int i = 1; i < n - 2; i++) {
            for (int j = i + 1; j < n - 1; j++) {
                if (!ag.contains(route.nodes[i-1], route.nodes[j])) continue;

                double old_c = inst.dist[route.nodes[i-1]][route.nodes[i]]
                             + inst.dist[route.nodes[j]][route.nodes[j+1]];
                double new_c = inst.dist[route.nodes[i-1]][route.nodes[j]]
                             + inst.dist[route.nodes[i]][route.nodes[j+1]];
                if (new_c >= old_c - EPS) continue;

                std::reverse(route.nodes.begin() + i, route.nodes.begin() + j + 1);
                if (compute_route_timing(inst, route)) {
                    compute_solution_cost(inst, sol);
                    return true;
                }
                std::reverse(route.nodes.begin() + i, route.nodes.begin() + j + 1);
                compute_route_timing(inst, route);
            }
        }
    }
    return false;
}

// 2. 1-1 Exchange: Swap two customers between/within routes
inline bool op_1_1_exchange(const Instance& inst, Solution& sol, const GranularArcSet& ag) {
    double old_cost = sol.total_cost;
    for (int r1 = 0; r1 < (int)sol.routes.size(); r1++) {
        auto& route1 = sol.routes[r1];
        for (int i = 1; i < (int)route1.nodes.size() - 1; i++) {
            if (inst.nodes[route1.nodes[i]].type != NodeType::CUSTOMER) continue;
            if (is_drone_customer(route1, route1.nodes[i])) continue;

            for (int r2 = r1; r2 < (int)sol.routes.size(); r2++) {
                auto& route2 = sol.routes[r2];
                int start_j = (r1 == r2) ? i + 1 : 1;
                for (int j = start_j; j < (int)route2.nodes.size() - 1; j++) {
                    if (inst.nodes[route2.nodes[j]].type != NodeType::CUSTOMER) continue;
                    if (is_drone_customer(route2, route2.nodes[j])) continue;
                    if (!ag.contains(route1.nodes[i-1], route2.nodes[j])) continue;

                    std::swap(route1.nodes[i], route2.nodes[j]);
                    bool f1 = compute_route_timing(inst, route1);
                    bool f2 = (r1 == r2) ? f1 : compute_route_timing(inst, route2);
                    if (f1 && f2) {
                        compute_solution_cost(inst, sol);
                        if (sol.total_cost < old_cost - EPS) return true;
                    }
                    std::swap(route1.nodes[i], route2.nodes[j]);
                    compute_route_timing(inst, route1);
                    if (r1 != r2) compute_route_timing(inst, route2);
                    sol.total_cost = old_cost;
                }
            }
        }
    }
    return false;
}

// 3. 2-2 Exchange
inline bool op_2_2_exchange(const Instance& inst, Solution& sol, const GranularArcSet& ag) {
    double old_cost = sol.total_cost;
    for (int r1 = 0; r1 < (int)sol.routes.size(); r1++) {
        auto& route1 = sol.routes[r1];
        for (int i = 1; i + 1 < (int)route1.nodes.size() - 1; i++) {
            if (inst.nodes[route1.nodes[i]].type != NodeType::CUSTOMER) continue;
            if (inst.nodes[route1.nodes[i+1]].type != NodeType::CUSTOMER) continue;

            for (int r2 = r1; r2 < (int)sol.routes.size(); r2++) {
                auto& route2 = sol.routes[r2];
                int start_j = (r1 == r2) ? i + 2 : 1;
                for (int j = start_j; j + 1 < (int)route2.nodes.size() - 1; j++) {
                    if (inst.nodes[route2.nodes[j]].type != NodeType::CUSTOMER) continue;
                    if (inst.nodes[route2.nodes[j+1]].type != NodeType::CUSTOMER) continue;
                    if (!ag.contains(route1.nodes[i-1], route2.nodes[j])) continue;

                    std::swap(route1.nodes[i], route2.nodes[j]);
                    std::swap(route1.nodes[i+1], route2.nodes[j+1]);
                    bool f1 = compute_route_timing(inst, route1);
                    bool f2 = (r1 == r2) ? f1 : compute_route_timing(inst, route2);
                    if (f1 && f2) {
                        compute_solution_cost(inst, sol);
                        if (sol.total_cost < old_cost - EPS) return true;
                    }
                    std::swap(route1.nodes[i], route2.nodes[j]);
                    std::swap(route1.nodes[i+1], route2.nodes[j+1]);
                    compute_route_timing(inst, route1);
                    if (r1 != r2) compute_route_timing(inst, route2);
                    sol.total_cost = old_cost;
                }
            }
        }
    }
    return false;
}

// 4. Relocate: Move a customer to another position (first improvement)
inline bool op_relocate(const Instance& inst, Solution& sol, const GranularArcSet& ag) {
    for (int r1 = 0; r1 < (int)sol.routes.size(); r1++) {
        for (int i = 1; i < (int)sol.routes[r1].nodes.size() - 1; i++) {
            int cust = sol.routes[r1].nodes[i];
            if (inst.nodes[cust].type != NodeType::CUSTOMER) continue;
            if (is_drone_customer(sol.routes[r1], cust)) continue;

            for (int r2 = 0; r2 < (int)sol.routes.size(); r2++) {
                for (int j = 1; j < (int)sol.routes[r2].nodes.size(); j++) {
                    if (r1 == r2 && (j == i || j == i + 1)) continue;
                    if (!ag.contains(sol.routes[r2].nodes[j-1], cust)) continue;

                    Solution backup = sol;
                    sol.routes[r1].nodes.erase(sol.routes[r1].nodes.begin() + i);
                    int adj_j = (r1 == r2 && j > i) ? j - 1 : j;
                    sol.routes[r2].nodes.insert(sol.routes[r2].nodes.begin() + adj_j, cust);

                    bool f1 = compute_route_timing(inst, sol.routes[r1]);
                    bool f2 = (r1 == r2) ? f1 : compute_route_timing(inst, sol.routes[r2]);
                    if (f1 && f2) {
                        compute_solution_cost(inst, sol);
                        if (sol.total_cost < backup.total_cost - EPS) return true;
                    }
                    sol = backup;
                }
            }
        }
    }
    return false;
}

// 5. Truck to drone
inline bool op_truck_to_drone(const Instance& inst, Solution& sol, const GranularArcSet& /*ag*/) {
    double old_cost = sol.total_cost;
    for (auto& route : sol.routes) {
        for (int k = 1; k + 1 < (int)route.nodes.size() - 1; k++) {
            int j = route.nodes[k];
            if (inst.nodes[j].type != NodeType::CUSTOMER) continue;
            if (inst.no_fly_customers.count(j)) continue;
            if (is_drone_customer(route, j) || is_robot_customer(route, j)) continue;

            int i_node = route.nodes[k - 1];
            int k_node = route.nodes[k + 1];

            double flight_time = inst.drone_time[i_node][j] + inst.drone_time[j][k_node];
            double energy = flight_time * 150.0 + inst.nodes[j].service_time * 100.0;
            if (energy > DRONE_ENDURANCE_KJ * 1000.0) continue;

            double old_truck = (inst.dist[i_node][j] + inst.dist[j][k_node]) / 1000.0 * TRUCK_COST_PER_KM;
            double new_truck = inst.dist[i_node][k_node] / 1000.0 * TRUCK_COST_PER_KM;
            double drone_cost = (inst.dist[i_node][j] + inst.dist[j][k_node]) / 1000.0 * DRONE_COST_PER_KM;

            if (new_truck + drone_cost >= old_truck - EPS) continue;

            DroneSortie ds{i_node, j, k_node, drone_cost};
            route.drone_sorties.push_back(ds);
            route.nodes.erase(route.nodes.begin() + k);

            if (compute_route_timing(inst, route)) {
                compute_solution_cost(inst, sol);
                if (sol.total_cost < old_cost - EPS) return true;
            }
            // Revert
            route.drone_sorties.pop_back();
            route.nodes.insert(route.nodes.begin() + k, j);
            compute_route_timing(inst, route);
            sol.total_cost = old_cost;
        }
    }
    return false;
}

// 6. Truck to robot
inline bool op_truck_to_robot(const Instance& inst, Solution& sol, const GranularArcSet& /*ag*/) {
    double old_cost = sol.total_cost;
    for (auto& route : sol.routes) {
        for (int k = 1; k + 1 < (int)route.nodes.size() - 1; k++) {
            int cust = route.nodes[k];
            if (inst.nodes[cust].type != NodeType::CUSTOMER) continue;
            if (is_drone_customer(route, cust) || is_robot_customer(route, cust)) continue;

            for (int sid : inst.station_ids) {
                double robot_trip = inst.robot_time[sid][cust] * 2;
                if (robot_trip > ROBOT_ENDURANCE_S) continue;

                double robot_cost = 2.0 * inst.dist[sid][cust] / 1000.0 * ROBOT_COST_PER_KM;
                int prev = route.nodes[k - 1], next = route.nodes[k + 1];
                double truck_save = (inst.dist[prev][cust] + inst.dist[cust][next]
                                   - inst.dist[prev][next]) / 1000.0 * TRUCK_COST_PER_KM;

                bool station_in = false;
                for (int nd : route.nodes) if (nd == sid) { station_in = true; break; }
                double station_cost = 0.0;
                int best_pos = 1;
                if (!station_in) {
                    double min_c = INF;
                    for (int p = 1; p < (int)route.nodes.size(); p++) {
                        int pv = route.nodes[p-1], nx = route.nodes[p];
                        double c = (inst.dist[pv][sid] + inst.dist[sid][nx] - inst.dist[pv][nx]) / 1000.0 * TRUCK_COST_PER_KM;
                        if (c < min_c) { min_c = c; best_pos = p; }
                    }
                    station_cost = min_c;
                }

                if (robot_cost + station_cost >= truck_save - EPS) continue;

                Solution backup = sol;
                RobotTask rt{sid, cust, robot_cost};
                route.robot_tasks.push_back(rt);
                route.nodes.erase(route.nodes.begin() + k);
                if (!station_in) {
                    int adj = best_pos > k ? best_pos - 1 : best_pos;
                    route.nodes.insert(route.nodes.begin() + adj, sid);
                }

                if (compute_route_timing(inst, route)) {
                    compute_solution_cost(inst, sol);
                    if (sol.total_cost < old_cost - EPS) return true;
                }
                sol = backup;
                break; // only try best station per customer
            }
        }
    }
    return false;
}

// 7. Drone-Robot exchange
inline bool op_drone_robot_exchange(const Instance& inst, Solution& sol, const GranularArcSet& /*ag*/) {
    double old_cost = sol.total_cost;
    for (auto& route : sol.routes) {
        for (int di = 0; di < (int)route.drone_sorties.size(); di++) {
            for (int ri = 0; ri < (int)route.robot_tasks.size(); ri++) {
                int dcust = route.drone_sorties[di].customer;
                int rcust = route.robot_tasks[ri].customer;

                if (inst.no_fly_customers.count(rcust)) continue;
                double d_flight = inst.drone_time[route.drone_sorties[di].launch_node][rcust]
                                + inst.drone_time[rcust][route.drone_sorties[di].rendezvous];
                if (d_flight * 150.0 + inst.nodes[rcust].service_time * 100.0 > DRONE_ENDURANCE_KJ * 1000.0) continue;
                if (inst.robot_time[route.robot_tasks[ri].station_id][dcust] * 2 > ROBOT_ENDURANCE_S) continue;

                Solution backup = sol;
                route.drone_sorties[di].customer = rcust;
                route.robot_tasks[ri].customer = dcust;
                route.drone_sorties[di].cost = (inst.dist[route.drone_sorties[di].launch_node][rcust]
                    + inst.dist[rcust][route.drone_sorties[di].rendezvous]) / 1000.0 * DRONE_COST_PER_KM;
                route.robot_tasks[ri].cost = 2.0 * inst.dist[route.robot_tasks[ri].station_id][dcust]
                    / 1000.0 * ROBOT_COST_PER_KM;

                if (compute_route_timing(inst, route)) {
                    compute_solution_cost(inst, sol);
                    if (sol.total_cost < old_cost - EPS) return true;
                }
                sol = backup;
            }
        }
    }
    return false;
}

// 8. Drone to truck
inline bool op_drone_to_truck(const Instance& inst, Solution& sol, const GranularArcSet& /*ag*/) {
    double old_cost = sol.total_cost;
    for (auto& route : sol.routes) {
        for (int di = 0; di < (int)route.drone_sorties.size(); di++) {
            auto ds = route.drone_sorties[di];
            int launch_idx = -1;
            for (int k = 0; k < (int)route.nodes.size(); k++) {
                if (route.nodes[k] == ds.launch_node) { launch_idx = k; break; }
            }
            if (launch_idx < 0) continue;

            Solution backup = sol;
            route.nodes.insert(route.nodes.begin() + launch_idx + 1, ds.customer);
            route.drone_sorties.erase(route.drone_sorties.begin() + di);

            if (compute_route_timing(inst, route)) {
                compute_solution_cost(inst, sol);
                if (sol.total_cost < old_cost - EPS) return true;
            }
            sol = backup;
        }
    }
    return false;
}

// ==================== SHAKING OPERATORS ====================

inline bool shake_swap_truck_nodes(const Instance& inst, Solution& sol) {
    auto& rng = get_rng();
    if (sol.routes.size() < 2) return false;
    for (int attempt = 0; attempt < 10; attempt++) {
        int r1 = std::uniform_int_distribution<int>(0, (int)sol.routes.size()-1)(rng);
        int r2 = std::uniform_int_distribution<int>(0, (int)sol.routes.size()-1)(rng);
        if (r1 == r2) continue;
        auto& route1 = sol.routes[r1]; auto& route2 = sol.routes[r2];
        if (route1.nodes.size() <= 2 || route2.nodes.size() <= 2) continue;
        int i = std::uniform_int_distribution<int>(1, (int)route1.nodes.size()-2)(rng);
        int j = std::uniform_int_distribution<int>(1, (int)route2.nodes.size()-2)(rng);
        if (inst.nodes[route1.nodes[i]].type != NodeType::CUSTOMER) continue;
        if (inst.nodes[route2.nodes[j]].type != NodeType::CUSTOMER) continue;
        std::swap(route1.nodes[i], route2.nodes[j]);
        if (compute_route_timing(inst, route1) && compute_route_timing(inst, route2)) {
            compute_solution_cost(inst, sol); return true;
        }
        std::swap(route1.nodes[i], route2.nodes[j]);
        compute_route_timing(inst, route1); compute_route_timing(inst, route2);
    }
    return false;
}

inline bool shake_insert_node(const Instance& inst, Solution& sol) {
    auto& rng = get_rng();
    if (sol.routes.empty()) return false;
    for (int attempt = 0; attempt < 10; attempt++) {
        int r1 = std::uniform_int_distribution<int>(0, (int)sol.routes.size()-1)(rng);
        if (sol.routes[r1].nodes.size() <= 2) continue;
        int i = std::uniform_int_distribution<int>(1, (int)sol.routes[r1].nodes.size()-2)(rng);
        if (inst.nodes[sol.routes[r1].nodes[i]].type != NodeType::CUSTOMER) continue;
        int cust = sol.routes[r1].nodes[i];
        Solution backup = sol;
        sol.routes[r1].nodes.erase(sol.routes[r1].nodes.begin() + i);
        int r2 = std::uniform_int_distribution<int>(0, (int)sol.routes.size()-1)(rng);
        int j = std::uniform_int_distribution<int>(1, std::max(1,(int)sol.routes[r2].nodes.size()-1))(rng);
        sol.routes[r2].nodes.insert(sol.routes[r2].nodes.begin() + j, cust);
        if (compute_route_timing(inst, sol.routes[r1]) &&
            (r1 == r2 || compute_route_timing(inst, sol.routes[r2]))) {
            compute_solution_cost(inst, sol); return true;
        }
        sol = backup;
    }
    return false;
}

inline bool shake_disassemble_drone(const Instance& inst, Solution& sol) {
    auto& rng = get_rng();
    std::vector<std::pair<int,int>> candidates;
    for (int r = 0; r < (int)sol.routes.size(); r++)
        for (int d = 0; d < (int)sol.routes[r].drone_sorties.size(); d++)
            candidates.push_back({r, d});
    if (candidates.empty()) return false;
    auto [r, di] = candidates[std::uniform_int_distribution<int>(0, (int)candidates.size()-1)(rng)];
    auto ds = sol.routes[r].drone_sorties[di];
    int launch_idx = -1;
    for (int k = 0; k < (int)sol.routes[r].nodes.size(); k++)
        if (sol.routes[r].nodes[k] == ds.launch_node) { launch_idx = k; break; }
    if (launch_idx < 0) return false;
    Solution backup = sol;
    sol.routes[r].nodes.insert(sol.routes[r].nodes.begin() + launch_idx + 1, ds.customer);
    sol.routes[r].drone_sorties.erase(sol.routes[r].drone_sorties.begin() + di);
    if (compute_route_timing(inst, sol.routes[r])) {
        compute_solution_cost(inst, sol); return true;
    }
    sol = backup;
    return false;
}

inline bool shake_robot_to_truck(const Instance& inst, Solution& sol) {
    auto& rng = get_rng();
    std::vector<std::pair<int,int>> candidates;
    for (int r = 0; r < (int)sol.routes.size(); r++)
        for (int ri = 0; ri < (int)sol.routes[r].robot_tasks.size(); ri++)
            candidates.push_back({r, ri});
    if (candidates.empty()) return false;
    auto [r, ri] = candidates[std::uniform_int_distribution<int>(0, (int)candidates.size()-1)(rng)];
    auto rt = sol.routes[r].robot_tasks[ri];
    Solution backup = sol;
    sol.routes[r].robot_tasks.erase(sol.routes[r].robot_tasks.begin() + ri);
    double best_c = INF; int best_pos = 1;
    for (int p = 1; p < (int)sol.routes[r].nodes.size(); p++) {
        int prev = sol.routes[r].nodes[p-1], next = sol.routes[r].nodes[p];
        double c = inst.dist[prev][rt.customer] + inst.dist[rt.customer][next] - inst.dist[prev][next];
        if (c < best_c) { best_c = c; best_pos = p; }
    }
    sol.routes[r].nodes.insert(sol.routes[r].nodes.begin() + best_pos, rt.customer);
    if (compute_route_timing(inst, sol.routes[r])) {
        compute_solution_cost(inst, sol); return true;
    }
    sol = backup;
    return false;
}

inline bool shake_drone_to_truck(const Instance& inst, Solution& sol) {
    return shake_disassemble_drone(inst, sol);
}

inline bool shake_move_robot_station(const Instance& inst, Solution& sol) {
    auto& rng = get_rng();
    std::vector<std::pair<int,int>> candidates;
    for (int r = 0; r < (int)sol.routes.size(); r++)
        for (int ri = 0; ri < (int)sol.routes[r].robot_tasks.size(); ri++)
            candidates.push_back({r, ri});
    if (candidates.empty()) return false;
    auto [r, ri] = candidates[std::uniform_int_distribution<int>(0, (int)candidates.size()-1)(rng)];
    std::vector<int> stations(inst.station_ids.begin(), inst.station_ids.end());
    if (stations.size() <= 1) return false;
    int new_s = stations[std::uniform_int_distribution<int>(0, (int)stations.size()-1)(rng)];
    if (new_s == sol.routes[r].robot_tasks[ri].station_id) return false;
    int cust = sol.routes[r].robot_tasks[ri].customer;
    if (inst.robot_time[new_s][cust] * 2 > ROBOT_ENDURANCE_S) return false;
    Solution backup = sol;
    sol.routes[r].robot_tasks[ri].station_id = new_s;
    sol.routes[r].robot_tasks[ri].cost = 2.0 * inst.dist[new_s][cust] / 1000.0 * ROBOT_COST_PER_KM;
    bool station_in = false;
    for (int nd : sol.routes[r].nodes) if (nd == new_s) { station_in = true; break; }
    if (!station_in) {
        double min_c = INF; int best_pos = 1;
        for (int p = 1; p < (int)sol.routes[r].nodes.size(); p++) {
            int prev = sol.routes[r].nodes[p-1], next = sol.routes[r].nodes[p];
            double c = inst.dist[prev][new_s] + inst.dist[new_s][next] - inst.dist[prev][next];
            if (c < min_c) { min_c = c; best_pos = p; }
        }
        sol.routes[r].nodes.insert(sol.routes[r].nodes.begin() + best_pos, new_s);
    }
    if (compute_route_timing(inst, sol.routes[r])) {
        compute_solution_cost(inst, sol); return true;
    }
    sol = backup;
    return false;
}

// Operator type aliases
using Operator = std::function<bool(const Instance&, Solution&, const GranularArcSet&)>;
using ShakeOp = std::function<bool(const Instance&, Solution&)>;

inline std::vector<Operator> get_intensification_operators() {
    return { op_2opt, op_1_1_exchange, op_2_2_exchange, op_relocate,
             op_truck_to_drone, op_truck_to_robot, op_drone_robot_exchange, op_drone_to_truck };
}

inline std::vector<ShakeOp> get_shaking_operators() {
    return { shake_swap_truck_nodes, shake_insert_node, shake_disassemble_drone,
             shake_robot_to_truck, shake_drone_to_truck, shake_move_robot_station };
}
