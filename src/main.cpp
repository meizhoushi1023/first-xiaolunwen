// ============================================================
// 3P-GMS-ILS for VRPD-RS-TW
// Three-Phase Granular Multi-Start Iterated Local Search
// for Vehicle Routing Problem with Drones, Robot Stations,
// and Time Windows
//
// Usage:
//   ./vrpd_rs_tw <instance_file> [max_restarts] [time_limit_s]
//   ./vrpd_rs_tw --generate <n_customers> <n_stations> [seed]
// ============================================================

#include "gms_ils.h"
#include "instance_io.h"

int main(int argc, char* argv[]) {
    Instance inst;

    if (argc >= 2 && std::string(argv[1]) == "--generate") {
        // Generate random instance
        int n_cust = (argc >= 3) ? std::atoi(argv[2]) : 20;
        int n_stat = (argc >= 4) ? std::atoi(argv[3]) : 3;
        int seed   = (argc >= 5) ? std::atoi(argv[4]) : 42;

        std::cout << "Generating random instance: " << n_cust << " customers, "
                  << n_stat << " stations, seed=" << seed << std::endl;
        inst = generate_random_instance(n_cust, n_stat, seed);
        save_instance(inst, "data/generated_instance.txt");
        std::cout << "Instance saved to data/generated_instance.txt" << std::endl;
    } else if (argc >= 2) {
        // Read instance from file
        std::string filename = argv[1];
        std::cout << "Reading instance from " << filename << std::endl;
        inst = read_instance(filename);
    } else {
        // Default: generate small test instance
        std::cout << "No input file specified. Generating default test instance (15 customers, 3 stations)." << std::endl;
        inst = generate_random_instance(15, 3, 42);
        save_instance(inst, "data/generated_instance.txt");
    }

    // Parse optional parameters
    int max_restarts = R_MAX;
    double time_limit = 7200.0;
    if (argc >= 3 && std::string(argv[1]) != "--generate") {
        max_restarts = std::atoi(argv[2]);
    }
    if (argc >= 4 && std::string(argv[1]) != "--generate") {
        time_limit = std::atof(argv[3]);
    }

    // Solve
    Solution best = solve_3p_gms_ils(inst, max_restarts, time_limit);

    // Print detailed solution
    std::cout << std::endl;
    print_solution(inst, best);

    // Verify feasibility
    std::cout << "\nFeasibility check: ";
    if (check_feasibility(inst, best)) {
        std::cout << "PASSED" << std::endl;
    } else {
        std::cout << "FAILED (some constraints may be violated)" << std::endl;
    }

    return 0;
}
