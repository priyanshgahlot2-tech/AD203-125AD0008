#include "io.h"
#include "types.h"
#include <iomanip>
#include <iostream>
#include <string>


int main(int argc, char* argv[]) {
    if (argc != 3) {
        std::cerr << "Usage: " << argv[0] << " <input.txt> <output.txt>\n";
        return 1;
    }

    Problem prob;
    std::string err;
    if (!loadProblem(argv[1], prob, err)) {
        std::cerr << "Input error: " << err << "\n";
        return 1;
    }

    Plan plan;
    if (!loadPlan(argv[2], (int)prob.helis.size(), plan, err)) {
        std::cerr << "Output parse error: " << err << "\n";
        return 1;
    }

    EvalResult res = evaluatePlan(prob, plan);
    if (!res.valid) {
        std::cerr << "INVALID: " << res.error << "\n";
        return 1;
    }

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "VALID\n";
    std::cout << "Total Value: " << res.total_value << "\n";
    std::cout << "Total Cost:  " << res.total_cost << "\n";
    std::cout << "Objective:   " << res.objective << "\n";
    return 0;
}
