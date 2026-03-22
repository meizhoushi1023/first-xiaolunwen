#pragma once
#include "types.h"
#include "timing.h"

// ============================================================
// Phase I: Initial Solution Construction (Algorithm 2)
// 1. Construct pure truck routes by angular partitioning
// 2. Insert robot station tasks (cheapest insertion)
// 3. Generate drone sorties
// ============================================================

// Sort customers by angle from depot, with time window tiebreak
inline std::vector<int> sort_by_angle(const Instance& inst) {
    std::vector<int> custs = inst.customer_ids;
    double dx0 = inst.nodes[inst.depot_id].x;
    double dy0 = inst.nodes[inst.depot_id].y;
    std::sort(custs.begin(), custs.end(), [&](int a, int b) {
        double ang_a = std::atan2(inst.nodes[a].y - dy0, inst.nodes[a].x - dx0);
        double ang_b = std::atan2(inst.nodes[b].y - dy0, inst.nodes[b].x - dx0);
        if (std::abs(ang_a - ang_b) > 0.3) return ang_a < ang_b;
        // Within similar angle sector, sort by time window start
        return inst.nodes[a].tw_early < inst.nodes[b].tw_early;
    });
    return custs;
}

// 2-opt improvement for a single route (distance-based, timing checked after)
inline void nn_improve(const Instance& inst, std::vector<int>& route_nodes) {
    if (route_nodes.size() <= 3) return;
    bool improved = true;
    while (improved) {
        improved = false;
        for (int i = 1; i < (int)route_nodes.size() - 2; i++) {
            for (int j = i + 1; j < (int)route_nodes.size() - 1; j++) {
                double old_cost = inst.dist[route_nodes[i-1]][route_nodes[i]]
                                + inst.dist[route_nodes[j]][route_nodes[j+1]];
                double new_cost = inst.dist[route_nodes[i-1]][route_nodes[j]]
                                + inst.dist[route_nodes[i]][route_nodes[j+1]];
                if (new_cost < old_cost - EPS) {
                    std::reverse(route_nodes.begin() + i, route_nodes.begin() + j + 1);
                    // Verify time windows by forward pass
                    bool tw_ok = true;
                    double t = 0.0;
                    for (int k = 1; k < (int)route_nodes.size(); k++) {
                        t += inst.truck_time[route_nodes[k-1]][route_nodes[k]];
                        auto& nd = inst.nodes[route_nodes[k]];
                        if (t < nd.tw_early) t = nd.tw_early;
                        if (nd.type == NodeType::CUSTOMER && t > nd.tw_late + EPS) {
                            tw_ok = false; break;
                        }
                        t += nd.service_time;
                    }
                    if (tw_ok) {
                        improved = true;
                    } else {
                        // Revert
                        std::reverse(route_nodes.begin() + i, route_nodes.begin() + j + 1);
                    }
                }
            }
        }
    }
}

// Step 1: Construct pure truck routes
inline Solution construct_truck_routes(const Instance& inst) {
    Solution sol;
    auto custs = sort_by_angle(inst);
    int n_cust = (int)custs.size();

    // Calculate number of routes needed
    double total_demand = 0.0;
    for (int c : custs) total_demand += inst.nodes[c].demand;
    int n_routes = std::max(1, (int)std::ceil(total_demand / inst.truck_capacity));

    // Partition customers into routes
    int per_route = (n_cust + n_routes - 1) / n_routes;
    int idx = 0;
    for (int r = 0; r < n_routes && idx < n_cust; r++) {
        TruckRoute route;
        route.nodes.push_back(inst.depot_id);
        double load = 0.0;
        int count = 0;
        while (idx < n_cust && count < per_route) {
            int c = custs[idx];
            if (load + inst.nodes[c].demand <= inst.truck_capacity + EPS) {
                route.nodes.push_back(c);
                load += inst.nodes[c].demand;
                count++;
            }
            idx++;
        }
        route.nodes.push_back(inst.depot_id);
        nn_improve(inst, route.nodes);
        sol.routes.push_back(route);
    }

    // Handle any remaining customers
    while (idx < n_cust) {
        TruckRoute route;
        route.nodes.push_back(inst.depot_id);
        route.nodes.push_back(custs[idx]);
        route.nodes.push_back(inst.depot_id);
        sol.routes.push_back(route);
        idx++;
    }

    return sol;
}

// Step 2: Insert robot station tasks
inline void insert_robot_tasks(const Instance& inst, Solution& sol) {
    if (inst.station_ids.empty()) return;

    for (auto& route : sol.routes) {
        std::vector<int> candidates;
        // Find customers on this route that could be served by robot
        for (int k = 1; k + 1 < (int)route.nodes.size(); k++) {
            int nd = route.nodes[k];
            if (inst.nodes[nd].type != NodeType::CUSTOMER) continue;
            candidates.push_back(k);
        }

        for (int ci = 0; ci < (int)candidates.size(); ci++) {
            int k = candidates[ci];
            int cust = route.nodes[k];

            // Find nearest robot station
            int best_station = -1;
            double best_cost = INF;

            for (int sid : inst.station_ids) {
                double robot_trip = inst.robot_time[sid][cust] * 2; // round trip
                if (robot_trip > ROBOT_ENDURANCE_S) continue;

                // Cost of inserting station into route + robot delivery
                // vs keeping truck delivery
                double robot_cost = 2.0 * inst.dist[sid][cust] / 1000.0 * ROBOT_COST_PER_KM;

                // Find cheapest position to insert station in route
                double min_insert = INF;
                for (int p = 1; p < (int)route.nodes.size(); p++) {
                    // Check if station already in route
                    bool already = false;
                    for (int nd : route.nodes) {
                        if (nd == sid) { already = true; break; }
                    }

                    double insert_cost;
                    if (already) {
                        insert_cost = 0.0; // no extra truck cost
                    } else {
                        int prev = route.nodes[p - 1];
                        int next = route.nodes[p];
                        insert_cost = (inst.dist[prev][sid] + inst.dist[sid][next]
                                     - inst.dist[prev][next]) / 1000.0 * TRUCK_COST_PER_KM;
                    }

                    double total = insert_cost + robot_cost;
                    // Compare with truck direct delivery cost (removal saving)
                    double truck_save = 0.0;
                    if (k > 0 && k < (int)route.nodes.size() - 1) {
                        int prev_c = route.nodes[k - 1];
                        int next_c = route.nodes[k + 1];
                        truck_save = (inst.dist[prev_c][cust] + inst.dist[cust][next_c]
                                    - inst.dist[prev_c][next_c]) / 1000.0 * TRUCK_COST_PER_KM;
                    }

                    if (total < truck_save - EPS && total < min_insert) {
                        min_insert = total;
                        best_station = sid;
                        best_cost = total;
                    }
                }
            }

            if (best_station >= 0) {
                // Add robot task
                RobotTask rt;
                rt.station_id = best_station;
                rt.customer = cust;
                rt.cost = best_cost;
                route.robot_tasks.push_back(rt);

                // Remove customer from truck route
                route.nodes.erase(route.nodes.begin() + k);

                // Insert station if not already in route
                bool station_in = false;
                for (int nd : route.nodes) {
                    if (nd == best_station) { station_in = true; break; }
                }
                if (!station_in) {
                    // Insert at cheapest position
                    double min_c = INF;
                    int best_pos = 1;
                    for (int p = 1; p < (int)route.nodes.size(); p++) {
                        int prev = route.nodes[p - 1];
                        int next = route.nodes[p];
                        double c = inst.dist[prev][best_station] + inst.dist[best_station][next]
                                 - inst.dist[prev][next];
                        if (c < min_c) { min_c = c; best_pos = p; }
                    }
                    route.nodes.insert(route.nodes.begin() + best_pos, best_station);
                }

                // Adjust indices for remaining candidates
                for (int& ci2 : candidates) {
                    if (ci2 > k) ci2--;
                }
            }
        }
    }
}

// Step 3: Generate drone sorties
inline void generate_drone_sorties(const Instance& inst, Solution& sol) {
    for (auto& route : sol.routes) {
        std::vector<int> to_remove;

        for (int k = 1; k + 1 < (int)route.nodes.size() - 1; k++) {
            int i_node = route.nodes[k - 1];
            int j_node = route.nodes[k];       // candidate for drone
            int k_node = route.nodes[k + 1];

            // Skip if not a customer, or in NFZ, or already robot-served
            if (inst.nodes[j_node].type != NodeType::CUSTOMER) continue;
            if (inst.no_fly_customers.count(j_node)) continue;
            if (is_robot_customer(route, j_node)) continue;

            // Cost comparison
            double truck_cost_ijk = (inst.dist[i_node][j_node] + inst.dist[j_node][k_node])
                                   / 1000.0 * TRUCK_COST_PER_KM;
            double truck_cost_ik = inst.dist[i_node][k_node] / 1000.0 * TRUCK_COST_PER_KM;
            double drone_cost_ijk = (inst.dist[i_node][j_node] + inst.dist[j_node][k_node])
                                   / 1000.0 * DRONE_COST_PER_KM;

            // Check drone endurance
            double drone_flight_time = inst.drone_time[i_node][j_node] + inst.drone_time[j_node][k_node];
            double energy = drone_flight_time * 150.0 + inst.nodes[j_node].service_time * 100.0;
            if (energy > DRONE_ENDURANCE_KJ * 1000.0) continue;

            // Drone is beneficial if: truck(i->k) + drone(i->j->k) < truck(i->j->k)
            if (truck_cost_ik + drone_cost_ijk < truck_cost_ijk - EPS) {
                DroneSortie ds;
                ds.launch_node = i_node;
                ds.customer = j_node;
                ds.rendezvous = k_node;
                ds.cost = drone_cost_ijk;
                route.drone_sorties.push_back(ds);
                to_remove.push_back(k);
            }
        }

        // Remove drone-served customers from truck route (reverse order)
        std::sort(to_remove.rbegin(), to_remove.rend());
        for (int idx : to_remove) {
            route.nodes.erase(route.nodes.begin() + idx);
        }
    }
}

// Phase I main: construct initial feasible solution
inline Solution phase1_construct(const Instance& inst) {
    Solution sol = construct_truck_routes(inst);
    insert_robot_tasks(inst, sol);
    generate_drone_sorties(inst, sol);

    // Compute timing and cost
    for (auto& route : sol.routes) {
        compute_route_timing(inst, route);
    }
    compute_solution_cost(inst, sol);

    return sol;
}
