#pragma once
#include "types.h"

// ============================================================
// Time Synchronization Module
// Computes arrival/departure times for truck, drone, robot
// with time window and endurance constraints
// ============================================================

// Check if a customer is served by drone in this route
inline bool is_drone_customer(const TruckRoute& route, int cust_id) {
    for (auto& ds : route.drone_sorties)
        if (ds.customer == cust_id) return true;
    return false;
}

// Check if a customer is served by robot in this route
inline bool is_robot_customer(const TruckRoute& route, int cust_id) {
    for (auto& rt : route.robot_tasks)
        if (rt.customer == cust_id) return true;
    return false;
}

// Get drone sortie launching at node i
inline const DroneSortie* get_drone_sortie_at(const TruckRoute& route, int node_id) {
    for (auto& ds : route.drone_sorties)
        if (ds.launch_node == node_id) return &ds;
    return nullptr;
}

// Get drone sortie returning at node k
inline const DroneSortie* get_drone_rendezvous_at(const TruckRoute& route, int node_id) {
    for (auto& ds : route.drone_sorties)
        if (ds.rendezvous == node_id) return &ds;
    return nullptr;
}

// Compute truck route timing with drone/robot synchronization
// Returns false if any constraint is violated
inline bool compute_route_timing(const Instance& inst, TruckRoute& route) {
    int n = (int)route.nodes.size();
    if (n < 2) return false;

    route.arrival_times.assign(n, 0.0);
    route.departure_times.assign(n, 0.0);

    // Depot start
    route.arrival_times[0] = 0.0;
    route.departure_times[0] = 0.0;

    // Track active drone sorties (launch_idx -> sortie)
    std::map<int, int> launch_to_sortie; // node_idx -> sortie index
    std::map<int, int> rendez_to_sortie; // node_idx -> sortie index

    for (int si = 0; si < (int)route.drone_sorties.size(); si++) {
        auto& ds = route.drone_sorties[si];
        // Find indices
        for (int k = 0; k < n; k++) {
            if (route.nodes[k] == ds.launch_node) launch_to_sortie[k] = si;
            if (route.nodes[k] == ds.rendezvous) rendez_to_sortie[k] = si;
        }
    }

    for (int k = 1; k < n; k++) {
        int prev = route.nodes[k - 1];
        int curr = route.nodes[k];

        // Truck arrival at node k
        double arrive = route.departure_times[k - 1] + inst.truck_time[prev][curr];
        auto& nd = inst.nodes[curr];

        // Wait for time window
        if (arrive < nd.tw_early) arrive = nd.tw_early;

        // Check time window violation (soft: allow if late, record violation)
        // In practice routes should be constructed to avoid this
        if (arrive > nd.tw_late + EPS) {
            // For depot returns, allow late arrival
            if (nd.type != NodeType::DEPOT)
                return false;
        }

        // Check if drone is returning here - truck must wait
        auto it = rendez_to_sortie.find(k);
        if (it != rendez_to_sortie.end()) {
            auto& ds = route.drone_sorties[it->second];
            // Find launch index
            int launch_idx = -1;
            for (int j = 0; j < k; j++) {
                if (route.nodes[j] == ds.launch_node) { launch_idx = j; break; }
            }
            if (launch_idx >= 0) {
                // Drone flight time: launch -> customer -> rendezvous
                double drone_launch_time = route.departure_times[launch_idx];
                double drone_to_cust = inst.drone_time[ds.launch_node][ds.customer];
                double drone_cust_service = inst.nodes[ds.customer].service_time;
                // Check customer time window for drone
                double drone_arrive_cust = drone_launch_time + drone_to_cust;
                if (drone_arrive_cust < inst.nodes[ds.customer].tw_early)
                    drone_arrive_cust = inst.nodes[ds.customer].tw_early;
                if (drone_arrive_cust > inst.nodes[ds.customer].tw_late + EPS)
                    return false;

                double drone_to_rendez = inst.drone_time[ds.customer][ds.rendezvous];
                double drone_return_time = drone_arrive_cust + drone_cust_service + drone_to_rendez;

                // Check drone endurance (simplified: flight time based)
                double total_flight = drone_to_cust + drone_to_rendez;
                // Energy model: power ~ speed^3, simplified as time-based
                double hover_time = 0.0;
                if (drone_arrive_cust > drone_launch_time + drone_to_cust)
                    hover_time = drone_arrive_cust - (drone_launch_time + drone_to_cust);
                // Simple endurance check: total time * power <= endurance
                // Power consumption ~150W flight, ~100W hover (simplified)
                double energy = total_flight * 150.0 + hover_time * 100.0 + drone_cust_service * 100.0;
                if (energy > DRONE_ENDURANCE_KJ * 1000.0) return false; // convert KJ to J

                // Truck must wait for drone
                if (arrive < drone_return_time)
                    arrive = drone_return_time;
            }
        }

        route.arrival_times[k] = arrive;

        // Service time at this node (if truck serves it)
        double service = nd.service_time;
        if (nd.type == NodeType::DEPOT) service = 0.0;

        // Departure time: after service, and after any drone launch
        double depart = arrive + service;

        route.departure_times[k] = depart;
    }

    // Process robot tasks timing
    for (auto& rt : route.robot_tasks) {
        // Find station index in route
        int station_idx = -1;
        for (int k = 0; k < n; k++) {
            if (route.nodes[k] == rt.station_id) { station_idx = k; break; }
        }
        if (station_idx < 0) return false;

        // Robot departs after truck arrives at station and unloads
        double robot_depart = route.arrival_times[station_idx] + inst.nodes[rt.station_id].service_time;

        // Robot travel to customer
        double robot_to_cust = inst.robot_time[rt.station_id][rt.customer];
        double robot_arrive_cust = robot_depart + robot_to_cust;

        // Check customer time window
        if (robot_arrive_cust < inst.nodes[rt.customer].tw_early)
            robot_arrive_cust = inst.nodes[rt.customer].tw_early;
        if (robot_arrive_cust > inst.nodes[rt.customer].tw_late + EPS)
            return false;

        // Check robot endurance
        double robot_total = robot_to_cust + ROBOT_SERVICE_TIME +
                             inst.robot_time[rt.customer][rt.station_id];
        if (robot_total > ROBOT_ENDURANCE_S) return false;
    }

    return true;
}

// Remove empty routes (depot-depot only, no drone/robot tasks)
inline void remove_empty_routes(Solution& sol) {
    sol.routes.erase(
        std::remove_if(sol.routes.begin(), sol.routes.end(), [](const TruckRoute& r) {
            return r.nodes.size() <= 2 && r.drone_sorties.empty() && r.robot_tasks.empty();
        }),
        sol.routes.end()
    );
}

// Compute total cost of solution
inline double compute_solution_cost(const Instance& inst, Solution& sol) {
    remove_empty_routes(sol);
    double total = 0.0;
    double max_return = 0.0;

    for (auto& route : sol.routes) {
        // Truck mileage cost
        for (int k = 0; k + 1 < (int)route.nodes.size(); k++) {
            int u = route.nodes[k], v = route.nodes[k + 1];
            total += inst.dist[u][v] / 1000.0 * TRUCK_COST_PER_KM;
        }

        // Drone sortie costs
        for (auto& ds : route.drone_sorties) {
            double d1 = inst.dist[ds.launch_node][ds.customer];
            double d2 = inst.dist[ds.customer][ds.rendezvous];
            ds.cost = (d1 + d2) / 1000.0 * DRONE_COST_PER_KM;
            total += ds.cost;
        }

        // Robot task costs
        for (auto& rt : route.robot_tasks) {
            double d = inst.dist[rt.station_id][rt.customer];
            rt.cost = 2.0 * d / 1000.0 * ROBOT_COST_PER_KM; // round trip
            total += rt.cost;
        }

        // Driver wage (based on route completion time)
        if (!route.departure_times.empty()) {
            double route_time = route.arrival_times.back();
            total += (route_time / 3600.0) * DRIVER_WAGE;
            max_return = std::max(max_return, route_time);
        }
    }

    sol.total_cost = total;
    sol.makespan = max_return;
    return total;
}

// Full feasibility check
inline bool check_feasibility(const Instance& inst, Solution& sol) {
    std::set<int> served;

    for (auto& route : sol.routes) {
        // Check route starts and ends at depot
        if (route.nodes.empty()) continue;
        if (route.nodes.front() != inst.depot_id) return false;
        if (route.nodes.back() != inst.depot_id) return false;

        // Check capacity
        double load = 0.0;
        for (int nd : route.nodes) {
            if (inst.nodes[nd].type == NodeType::CUSTOMER && !is_drone_customer(route, nd) && !is_robot_customer(route, nd))
                load += inst.nodes[nd].demand;
        }
        for (auto& ds : route.drone_sorties)
            load += inst.nodes[ds.customer].demand;
        for (auto& rt : route.robot_tasks)
            load += inst.nodes[rt.customer].demand;

        if (load > inst.truck_capacity + EPS) return false;

        // Track served customers
        for (int nd : route.nodes) {
            if (inst.nodes[nd].type == NodeType::CUSTOMER && !is_drone_customer(route, nd) && !is_robot_customer(route, nd))
                served.insert(nd);
        }
        for (auto& ds : route.drone_sorties) {
            if (served.count(ds.customer)) return false; // already served
            served.insert(ds.customer);
            // Drone cannot serve NFZ customers
            if (inst.no_fly_customers.count(ds.customer)) return false;
        }
        for (auto& rt : route.robot_tasks) {
            if (served.count(rt.customer)) return false;
            served.insert(rt.customer);
            // Station must exist
            if (!inst.station_ids.count(rt.station_id)) return false;
        }

        // Timing check
        if (!compute_route_timing(inst, route)) return false;
    }

    // All customers served exactly once
    for (int cid : inst.customer_ids) {
        if (!served.count(cid)) return false;
    }

    return true;
}
