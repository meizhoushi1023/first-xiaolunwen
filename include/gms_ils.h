#pragma once
#include "types.h"
#include "timing.h"
#include "phase1.h"
#include "operators.h"

// ============================================================
// 3P-GMS-ILS: Three-Phase Granular Multi-Start ILS
// Algorithm 1 (Main), Algorithm 3 (Phase II), Algorithm 4 (Phase III)
// ============================================================

// Phase III: Intensification Search (Algorithm 4)
// Granular neighborhood local search with randomized operator order
inline bool phase3_intensification(const Instance& inst, Solution& sol,
                                    GranularArcSet& ag) {
    auto ops = get_intensification_operators();
    auto& rng = get_rng();

    // Randomize operator order
    std::vector<int> order(ops.size());
    std::iota(order.begin(), order.end(), 0);
    std::shuffle(order.begin(), order.end(), rng);

    bool any_improved = false;
    bool improved = true;
    int max_iter = 50; // limit iterations to avoid excessive runtime
    int iter = 0;

    while (improved && iter < max_iter) {
        improved = false;
        std::shuffle(order.begin(), order.end(), rng);
        iter++;

        for (int idx : order) {
            if (ops[idx](inst, sol, ag)) {
                improved = true;
                any_improved = true;
                break; // restart operator loop on improvement
            }
        }
    }

    return any_improved;
}

// Phase II: Diversification Search (Algorithm 3)
// Shaking + multi-start restart
inline bool phase2_diversification(const Instance& inst, Solution& sol,
                                     Solution& best_sol,
                                     std::vector<Solution>& restart_list,
                                     GranularArcSet& ag,
                                     int& shake_count) {
    auto shake_ops = get_shaking_operators();
    int n_shake = (int)shake_ops.size();

    bool improved_overall = false;

    // Try each shaking operator sequentially
    for (int s = 0; s < n_shake; s++) {
        Solution shaken = copy_solution(sol);

        // Apply shaking
        if (!shake_ops[s](inst, shaken)) continue;

        // Apply Phase III intensification to shaken solution
        phase3_intensification(inst, shaken, ag);

        // Check if improved
        if (shaken < sol) {
            sol = shaken;
            shake_count = 0;
            improved_overall = true;

            // Update best solution
            if (sol < best_sol) {
                best_sol = sol;
                // Rebuild granular arc set
                ag.build(inst, best_sol, BETA);
            }

            // Add to restart list
            restart_list.push_back(sol);
            break; // Restart shaking from first operator
        }
    }

    if (!improved_overall) {
        shake_count++;
    }

    return improved_overall;
}

// Main algorithm: 3P-GMS-ILS (Algorithm 1)
inline Solution solve_3p_gms_ils(const Instance& inst, int max_restarts = R_MAX,
                                   double time_limit_s = 7200.0) {
    auto start_time = std::chrono::steady_clock::now();

    std::cout << "=== 3P-GMS-ILS for VRPD-RS-TW ===" << std::endl;
    std::cout << "Customers: " << inst.n_customers
              << ", Stations: " << inst.n_stations
              << ", R_max: " << max_restarts
              << ", Beta: " << BETA << std::endl;

    // ---- Phase I: Initial Solution Construction ----
    std::cout << "\n[Phase I] Constructing initial solution..." << std::endl;
    Solution current = phase1_construct(inst);
    Solution best = copy_solution(current);

    std::cout << "Initial cost: " << current.total_cost
              << ", Makespan: " << current.makespan
              << ", Routes: " << current.routes.size() << std::endl;

    // ---- Build granular arc set ----
    GranularArcSet ag;
    ag.build(inst, best, BETA);
    std::cout << "Granular arc set built (threshold=" << ag.threshold << ")" << std::endl;

    // ---- Apply initial intensification ----
    std::cout << "\n[Phase III] Initial intensification..." << std::endl;
    phase3_intensification(inst, current, ag);
    if (current < best) {
        best = current;
        ag.build(inst, best, BETA);
    }
    std::cout << "After initial intensification: cost=" << current.total_cost
              << ", makespan=" << current.makespan << std::endl;

    // ---- Multi-start loop ----
    std::vector<Solution> restart_list;
    restart_list.push_back(best);

    int restart_count = 0;
    int shake_count = 0;
    int no_improve_limit = 6; // If all 6 shaking operators fail, do restart

    std::cout << "\n[Main Loop] Starting multi-start ILS (R=" << max_restarts << ")..." << std::endl;

    while (restart_count < max_restarts) {
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - start_time).count();
        if (elapsed > time_limit_s) {
            std::cout << "Time limit reached (" << elapsed << "s)" << std::endl;
            break;
        }

        // ---- Phase II: Diversification ----
        bool improved = phase2_diversification(inst, current, best, restart_list, ag, shake_count);

        if (!improved && shake_count >= no_improve_limit) {
            // Multi-start restart: pick a solution from restart list
            restart_count++;
            std::cout << "  Restart " << restart_count << "/" << max_restarts
                      << " | Best cost: " << best.total_cost
                      << " | Elapsed: " << elapsed << "s" << std::endl;

            if (!restart_list.empty()) {
                auto& rng = get_rng();
                // Pick one of the best solutions and perturb
                // Sort by cost, pick from top 30%
                std::sort(restart_list.begin(), restart_list.end());
                int pool_size = std::max(1, (int)(restart_list.size() * 0.3));
                int pick = std::uniform_int_distribution<int>(0, pool_size - 1)(rng);
                current = copy_solution(restart_list[pick]);

                // Apply random perturbation
                auto shake_ops = get_shaking_operators();
                for (int s = 0; s < 3; s++) {
                    int op = std::uniform_int_distribution<int>(0, (int)shake_ops.size()-1)(rng);
                    shake_ops[op](inst, current);
                }
            } else {
                // Reconstruct from scratch
                current = phase1_construct(inst);
            }

            // Re-intensify
            phase3_intensification(inst, current, ag);

            if (current < best) {
                best = current;
                ag.build(inst, best, BETA);
                std::cout << "  ** New best: cost=" << best.total_cost
                          << ", makespan=" << best.makespan << std::endl;
            }

            shake_count = 0;
            restart_list.push_back(current);

            // Update granular arc set periodically
            ag.build(inst, best, BETA);
        }
    }

    auto end_time = std::chrono::steady_clock::now();
    double total_time = std::chrono::duration<double>(end_time - start_time).count();

    std::cout << "\n=== Algorithm Complete ===" << std::endl;
    std::cout << "Total time: " << total_time << "s" << std::endl;
    std::cout << "Restarts used: " << restart_count << std::endl;
    std::cout << "Best cost: " << best.total_cost << std::endl;
    std::cout << "Best makespan: " << best.makespan << std::endl;

    return best;
}
