#include "astar.h"
#include "bnb.h"
#include "io.h"
#include "local_search.h"
#include "types.h"
#include <algorithm>
#include <iostream>
#include <string>

int main(int argc, char* argv[]) {
    if(argc < 3 || argc > 4){
        std::cerr << "Usage: " << argv[0] << " <input.txt> <output.txt> [auto|local|bnb|astar]\n";
        return 1;
    }

    std::string input_path = argv[1];
    std::string output_path = argv[2];
    std::string strategy = (argc == 4) ? argv[3] : "auto";

    Problem prob;
    std::string err;
    if (!loadProblem(input_path, prob, err)) {
        std::cerr << "Error loading input: " << err << "\n";
        return 1;
    }

    // Leave a small safety margin so we always finish before the hard time limit
    double total_sec = std::max(0.5, prob.time_limit_min * 60.0);
    double safety_margin = std::max(0.25, std::min(3.0, total_sec * 0.05));
    double budget = std::max(0.2, total_sec - safety_margin);

    Plan best_plan;
    if (strategy == "local") {
        best_plan = solveLocalSearch(prob, budget, output_path);
    } else if (strategy == "bnb") {
        best_plan = solveBranchAndBound(prob, budget, output_path);
    } else if (strategy == "astar") {
        best_plan = solveAStar(prob, budget, output_path, 1.0);
    } else if (strategy == "auto") {
        // Use BnB briefly on small instances, then refine with local search
        if (prob.villages.size() <= 6 && prob.helis.size() <= 3) {
            double bnb_budget = std::min(5.0, budget * 0.25);
            Plan bnb_plan = solveBranchAndBound(prob, bnb_budget, output_path);
            Plan ls_plan = solveLocalSearch(prob, budget - bnb_budget, "");
            EvalResult bnb_eval = evaluatePlan(prob, bnb_plan);
            EvalResult ls_eval = evaluatePlan(prob, ls_plan);

            if(ls_eval.valid && (!bnb_eval.valid || ls_eval.objective > bnb_eval.objective))
                best_plan = ls_plan;
            else
                best_plan = bnb_plan;
        } else {
            best_plan = solveLocalSearch(prob, budget, output_path);
        }
    } else {
        std::cerr << "Unknown strategy: " << strategy << "\n";
        return 1;
    }

    if (!savePlan(output_path, best_plan)) {
        std::cerr << "Error writing output\n";
        return 1;
    }
    EvalResult res = evaluatePlan(prob, best_plan);
    if(!res.valid){
        std::cerr << "Invalid plan: " << res.error << "\n";
        return 1;
    }

    return 0;
}
