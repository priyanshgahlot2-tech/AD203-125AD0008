#include "astar.h"
#include "bnb.h"
#include "cargo.h"
#include "io.h"
#include "local_search.h"
#include "types.h"
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>


void runUnitTests() {
    std::cout << "[Unit Tests]\n";

    Problem sample_prob;
    std::string err;
    assert(loadProblem("tests/sample_in.txt", sample_prob, err));
    Plan sample_plan;
    assert(loadPlan("tests/sample_out_expected.txt", (int)sample_prob.helis.size(), sample_plan, err));
    EvalResult sample_ev = evaluatePlan(sample_prob, sample_plan);
    assert(sample_ev.valid);
    assert(std::abs(sample_ev.objective - 18251.0) < 1e-6);
    std::cout << "  PASS: Sample expected output evaluates to 18251\n";

    CargoMix m1 = optimizeCargo(100.0, 18000, 2000, sample_prob);
    assert(m1.d == 10000 && m1.p == 0 && m1.o == 0);
    CargoMix m1_cap = optimizeCargo(100.0, 9000, 2000, sample_prob);
    assert(m1_cap.d == 9000 && m1_cap.p == 0 && m1_cap.o == 2000);
    CargoMix m2 = optimizeCargo(100.0, 9000, 0, sample_prob);
    assert(m2.d == 8889 && m2.p == 111 && m2.o == 0);
    std::cout << "  PASS: Cargo optimizer reproduces optimal sample mixes\n";

    Plan bad1 = sample_plan;
    bad1.heli_trips[0][0].pick_d += 10000;
    assert(!evaluatePlan(sample_prob, bad1).valid);

    Plan bad2 = sample_plan;
    bad2.heli_trips[0][0].drops[0].d += 1;
    assert(!evaluatePlan(sample_prob, bad2).valid);

    Plan bad3 = sample_plan;
    bad3.heli_trips[0][0].drops.clear();
    assert(!evaluatePlan(sample_prob, bad3).valid);

    Plan bad4 = sample_plan;
    for (int i = 0; i < 5; i++) {
        bad4.heli_trips[0].push_back(sample_plan.heli_trips[0][0]);
    }
    assert(!evaluatePlan(sample_prob, bad4).valid);

    std::cout << "  PASS: Evaluator catches weight, drop>pickup, empty-trip, and D_max violations\n";
}

void runBenchmarks() {
    std::cout << "\n[Strategy Comparison Benchmarks]\n";
    std::vector<std::string> files;
    files.push_back("tests/tiny_in.txt");
    files.push_back("tests/medium_in.txt");
    files.push_back("tests/large_in.txt");

    std::cout << std::left << std::setw(22) << "Test Case"
              << std::setw(14) << "LocalSearch"
              << std::setw(14) << "BnB"
              << std::setw(14) << "A*"
              << "\n";
    std::cout << std::string(64, '-') << "\n";

    for (int i = 0; i < (int)files.size(); i++) {
        std::string path = files[i];
        Problem prob;
        std::string err;
        assert(loadProblem(path, prob, err));
        double budget = std::max(0.5, prob.time_limit_min * 60.0 - 0.5);

        Plan p_ls = solveLocalSearch(prob, budget);
        EvalResult e_ls = evaluatePlan(prob, p_ls);
        assert(e_ls.valid);

        Plan p_bnb = solveBranchAndBound(prob, budget);
        EvalResult e_bnb = evaluatePlan(prob, p_bnb);
        assert(e_bnb.valid);

        Plan p_astar = solveAStar(prob, budget, "", 1.0);
        EvalResult e_astar = evaluatePlan(prob, p_astar);
        assert(e_astar.valid);

        std::cout << std::left << std::setw(22) << path
                  << std::fixed << std::setprecision(2)
                  << std::setw(14) << e_ls.objective
                  << std::setw(14) << e_bnb.objective
                  << std::setw(14) << e_astar.objective
                  << "\n";
    }
}

int main() {
    runUnitTests();
    runBenchmarks();
    std::cout << "\nAll tests passed!\n";
    return 0;
}
