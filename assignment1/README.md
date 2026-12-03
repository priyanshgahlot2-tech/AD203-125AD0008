# Flood Relief Helicopter Routing (AI Assignment 1)

## Language
C++17 (standard library only, tested with `g++ 16.1.0` and compatible with Ubuntu `g++ -O2 -std=c++17`).

## Files
- `main.cpp` — CLI entry point and strategy dispatcher (`auto`, `local`, `bnb`, `astar`).
- `types.h` — Problem entities (`Point`, `Village`, `Helicopter`, `Problem`, `Trip`, `Plan`).
- `io.h` — Input parser, output writer, and full constraint/objective evaluator (`evaluatePlan`).
- `cargo.h` — Optimal cargo mix solver (`optimizeCargo`) and per-village drop distributor (`buildTripFromRoute`).
- `local_search.h` — Greedy constructive baseline + Simulated Annealing / Hill Climbing local search.
- `bnb.h` — Depth-First Branch and Bound with admissible upper bound and canonical trip ordering.
- `astar.h` — A* (Best-First) heuristic search with admissible upper bound.
- `validator.cpp` — Standalone plan validator and scorer.
- `test_suite.cpp` — Unit tests and strategy comparison benchmarks.
- `tests/` — Sample and synthetic test inputs (`sample_in.txt`, `tiny_in.txt`, `medium_in.txt`, `large_in.txt`).
- `writeup.txt` — Honour code, approach summary, and strategy comparison.

## Compile & Run

### Main Solver
```bash
g++ -O2 -std=c++17 -o main main.cpp
./main input.txt output.txt
```

### Selecting a Specific Search Strategy
An optional third argument selects the strategy:
```bash
./main input.txt output.txt auto    # Default: BnB + Local Search on small instances, Local Search on larger ones
./main input.txt output.txt local   # Local Search (Greedy + Simulated Annealing)
./main input.txt output.txt bnb     # Depth-First Branch and Bound
./main input.txt output.txt astar   # A* Heuristic Search
```

### Validator
```bash
g++ -O2 -std=c++17 -o validator validator.cpp
./validator input.txt output.txt
```

### Test Suite
```bash
g++ -O2 -std=c++17 -o test_suite test_suite.cpp
./test_suite
```

## AI Assistance Notice
Even though I have taken help from the following LLM in terms of discussing ideas, C++ structure, code style review, test design, and maintaining the GitHub README/profile for this project, all code is understood and maintained by me:
- **Priyansh Gahlot (125AD0008)**
- **Gemini** — used for discussing algorithm ideas, C++ structure, readability improvements, test design, and maintaining the GitHub README/profile for this project.
