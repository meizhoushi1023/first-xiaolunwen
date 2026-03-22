#pragma once
#include "types.h"

// ============================================================
// Instance I/O: Read problem instance from file
// Format:
//   Line 1: n_customers n_stations truck_capacity
//   Line 2..n_nodes+1: id type x y demand tw_early tw_late service_time no_fly
//     type: 0=depot, 1=customer, 2=robot_station
//     no_fly: 0 or 1
// ============================================================

inline Instance read_instance(const std::string& filename) {
    Instance inst;
    std::ifstream fin(filename);
    if (!fin.is_open()) {
        std::cerr << "Error: cannot open " << filename << std::endl;
        exit(1);
    }

    fin >> inst.n_customers >> inst.n_stations >> inst.truck_capacity;
    inst.n_nodes = 1 + inst.n_customers + inst.n_stations; // depot + customers + stations
    inst.depot_id = 0;

    inst.nodes.resize(inst.n_nodes);
    for (int i = 0; i < inst.n_nodes; i++) {
        int id, tp, nf;
        double x, y, dem, ew, lw, st;
        fin >> id >> tp >> x >> y >> dem >> ew >> lw >> st >> nf;
        inst.nodes[i] = {id, static_cast<NodeType>(tp), x, y, dem, ew, lw, st, nf != 0};
        if (tp == 0) inst.depot_id = id;
        if (tp == 1) inst.customer_ids.push_back(id);
        if (tp == 2) inst.station_ids.insert(id);
        if (nf) inst.no_fly_customers.insert(id);
    }

    inst.compute_matrices();
    return inst;
}

// Write solution to stdout
inline void print_solution(const Instance& /*inst*/, const Solution& sol) {
    std::cout << "=== Solution ===" << std::endl;
    std::cout << "Total cost: " << sol.total_cost << std::endl;
    std::cout << "Makespan:   " << sol.makespan << std::endl;
    std::cout << "Routes:     " << sol.routes.size() << std::endl;

    for (int r = 0; r < (int)sol.routes.size(); r++) {
        auto& route = sol.routes[r];
        std::cout << "\nRoute " << r << ": ";
        for (int nd : route.nodes) std::cout << nd << " ";
        std::cout << std::endl;

        if (!route.drone_sorties.empty()) {
            std::cout << "  Drone sorties:" << std::endl;
            for (auto& ds : route.drone_sorties) {
                std::cout << "    Launch=" << ds.launch_node
                          << " Customer=" << ds.customer
                          << " Rendezvous=" << ds.rendezvous
                          << " Cost=" << ds.cost << std::endl;
            }
        }
        if (!route.robot_tasks.empty()) {
            std::cout << "  Robot tasks:" << std::endl;
            for (auto& rt : route.robot_tasks) {
                std::cout << "    Station=" << rt.station_id
                          << " Customer=" << rt.customer
                          << " Cost=" << rt.cost << std::endl;
            }
        }
        if (!route.arrival_times.empty()) {
            std::cout << "  Arrival times: ";
            for (double t : route.arrival_times) std::cout << t << " ";
            std::cout << std::endl;
            std::cout << "  Departure times: ";
            for (double t : route.departure_times) std::cout << t << " ";
            std::cout << std::endl;
        }
    }
}

// Generate a random test instance
inline Instance generate_random_instance(int n_cust, int n_stat, int seed = 42) {
    Instance inst;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> coord_dist(0.0, 10000.0);
    std::uniform_real_distribution<double> demand_dist(1.0, 10.0);

    inst.n_customers = n_cust;
    inst.n_stations = n_stat;
    inst.n_nodes = 1 + n_cust + n_stat;
    inst.truck_capacity = 100.0;
    inst.depot_id = 0;

    // Depot at center
    inst.nodes.push_back({0, NodeType::DEPOT, 5000.0, 5000.0, 0.0, 0.0, 100000.0, 0.0, false});

    // Customers
    for (int i = 1; i <= n_cust; i++) {
        double x = coord_dist(rng);
        double y = coord_dist(rng);
        double dem = demand_dist(rng);
        double tw_start = std::uniform_real_distribution<double>(0.0, 2000.0)(rng);
        double tw_end = tw_start + std::uniform_real_distribution<double>(5000.0, 20000.0)(rng);
        bool nfz = (std::uniform_int_distribution<int>(0, 9)(rng) < 2); // 20% in NFZ
        inst.nodes.push_back({i, NodeType::CUSTOMER, x, y, dem, tw_start, tw_end,
                              TRUCK_SERVICE_TIME, nfz});
        inst.customer_ids.push_back(i);
        if (nfz) inst.no_fly_customers.insert(i);
    }

    // Robot stations
    for (int i = 0; i < n_stat; i++) {
        int id = n_cust + 1 + i;
        double x = coord_dist(rng);
        double y = coord_dist(rng);
        inst.nodes.push_back({id, NodeType::ROBOT_STATION, x, y, 0.0, 0.0, 100000.0, 0.0, false});
        inst.station_ids.insert(id);
    }

    inst.compute_matrices();
    return inst;
}

// Save instance to file
inline void save_instance(const Instance& inst, const std::string& filename) {
    std::ofstream fout(filename);
    fout << inst.n_customers << " " << inst.n_stations << " " << inst.truck_capacity << "\n";
    for (auto& nd : inst.nodes) {
        fout << nd.id << " " << (int)nd.type << " "
             << nd.x << " " << nd.y << " "
             << nd.demand << " " << nd.tw_early << " " << nd.tw_late << " "
             << nd.service_time << " " << (nd.in_no_fly_zone ? 1 : 0) << "\n";
    }
    fout.close();
}
