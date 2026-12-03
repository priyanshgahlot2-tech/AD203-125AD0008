#ifndef BNB_H
#define BNB_H

#include "cargo.h"
#include "io.h"
#include "local_search.h"
#include "types.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

struct RouteOption {
    std::vector<int> villages;
    double distance;
    double cost;
};

struct BranchChoice {
    int route_idx;
    double net_val;
    Trip trip;
    double dist;
};

inline bool sortByNetVal(const BranchChoice& a, const BranchChoice& b) {
    return a.net_val > b.net_val;
}

// Generates feasible 1-village and 2-village routes for helicopter h
inline std::vector<RouteOption> makeRoutes(const Problem& prob, int h) {
    std::vector<RouteOption> routes;
    Helicopter heli = prob.helis[h];
    Point home = prob.cities[heli.home_city - 1];
    int V = (int)prob.villages.size();

    for(int v = 0; v < V; v++){
        double d = 2.0 * dist(home, prob.villages[v].pos);
        if(d <= heli.dcap - 1e-9 && d <= prob.D_max - 1e-9)
            routes.push_back({{v + 1}, d, heli.F + heli.alpha * d});
    }

    if (V <= 20) {
        for (int v1 = 0; v1 < V; v1++) {
            for (int v2 = v1 + 1; v2 < V; v2++) {
                double d12 = dist(home, prob.villages[v1].pos) + dist(prob.villages[v1].pos, prob.villages[v2].pos) + dist(prob.villages[v2].pos, home);
                double d21 = dist(home, prob.villages[v2].pos) + dist(prob.villages[v2].pos, prob.villages[v1].pos) + dist(prob.villages[v1].pos, home);
                std::vector<int> r;
                double d;
                if (d12 <= d21) {
                    r = {v1 + 1, v2 + 1};
                    d = d12;
                } else {
                    r = {v2 + 1, v1 + 1};
                    d = d21;
                }
                if (d <= heli.dcap - 1e-9 && d <= prob.D_max - 1e-9) {
                    routes.push_back({r, d, heli.F + heli.alpha * d});
                }
            }
        }
    }
    return routes;
}

// Admissible upper bound on remaining achievable net value
inline double getUpperBound(const Problem& prob, int cur_h, double cur_rem_dist,
                            const std::vector<long long>& rem_meals,
                            const std::vector<long long>& rem_other,
                            const std::vector<double>& min_round_dist) {
    int H = (int)prob.helis.size();
    int V = (int)prob.villages.size();
    long long total_meals = 0, total_other = 0;
    for(int v = 0; v < V; v++){
        total_meals += rem_meals[v];
        total_other += rem_other[v];
    }
    if(total_meals == 0 && total_other == 0) return 0.0;

    double demand_bound = total_meals * prob.v_p + total_other * prob.v_o;
    double cap_bound = 0.0;

    for (int h = cur_h; h < H; h++) {
        double rem_dist = (h == cur_h) ? cur_rem_dist : prob.D_max;
        double min_dist = min_round_dist[h];
        if (min_dist > prob.helis[h].dcap + 1e-9 || min_dist > rem_dist + 1e-9) continue;

        long long max_trips = (min_dist > 1e-9) ? (long long)std::floor((rem_dist + 1e-9) / min_dist) : 1000000LL;
        if (max_trips <= 0) continue;

        CargoMix best_mix = optimizeCargo(prob.helis[h].wcap, total_meals, total_other, prob);
        double min_cost = prob.helis[h].F + prob.helis[h].alpha * min_dist;
        if (best_mix.value - min_cost > 0.0) {
            cap_bound += max_trips * (best_mix.value - min_cost);
        }
    }
    return std::min(demand_bound, cap_bound);
}

struct BnBState {
    const Problem& prob;
    std::vector<std::vector<RouteOption>> cand_routes;
    std::vector<double> min_round_dist;
    Plan best_plan;
    double best_obj;
    std::string out_file;
    std::chrono::steady_clock::time_point start_time;
    double time_budget_sec;
    long long nodes_visited;
    bool timed_out;

    BnBState(const Problem& p)
        : prob(p), best_obj(0.0), time_budget_sec(50.0), nodes_visited(0), timed_out(false) {}
};

// Recursive depth-first branch and bound search
inline void dfsSearch(BnBState& state, int h, int min_route_idx, double rem_dist, double cur_obj,
                      std::vector<long long>& rem_meals, std::vector<long long>& rem_other, Plan& cur_plan) {
    if (state.timed_out) return;
    state.nodes_visited++;
    if (state.nodes_visited % 1024 == 0 && getElapsedSec(state.start_time) >= state.time_budget_sec) {
        state.timed_out = true;
        return;
    }

    int H = (int)state.prob.helis.size();
    if (h >= H) {
        if (cur_obj > state.best_obj + 1e-9) {
            state.best_obj = cur_obj;
            state.best_plan = cur_plan;
            if (!state.out_file.empty()) savePlan(state.out_file, state.best_plan);
        }
        return;
    }

    double ub = getUpperBound(state.prob, h, rem_dist, rem_meals, rem_other, state.min_round_dist);
    if(cur_obj + ub <= state.best_obj + 1e-9) return;

    std::vector<BranchChoice> choices;
    const std::vector<RouteOption>& routes = state.cand_routes[h];
    for (int r_idx = min_route_idx; r_idx < (int)routes.size(); r_idx++) {
        const RouteOption& cr = routes[r_idx];
        if(cr.distance > rem_dist - 1e-9) continue;

        std::vector<long long> temp_meals = rem_meals;
        std::vector<long long> temp_other = rem_other;
        Trip trip = buildTripFromRoute(cr.villages, temp_meals, temp_other, state.prob.helis[h].wcap, state.prob);
        if(trip.drops.empty()) continue;

        double val = trip.pick_d * state.prob.v_d + trip.pick_p * state.prob.v_p + trip.pick_o * state.prob.v_o;
        if (val - cr.cost > 1e-9) {
            choices.push_back({r_idx, val - cr.cost, trip, cr.distance});
        }
    }
    std::sort(choices.begin(), choices.end(), sortByNetVal);

    for (int i = 0; i < (int)choices.size(); i++) {
        if (state.timed_out) return;
        const BranchChoice& opt = choices[i];
        for (int j = 0; j < (int)opt.trip.drops.size(); j++) {
            int v_idx = opt.trip.drops[j].village_id - 1;
            rem_meals[v_idx] -= (opt.trip.drops[j].p + opt.trip.drops[j].d);
            rem_other[v_idx] -= opt.trip.drops[j].o;
        }
        cur_plan.heli_trips[h].push_back(opt.trip);
        dfsSearch(state, h, opt.route_idx, rem_dist - opt.dist, cur_obj + opt.net_val, rem_meals, rem_other, cur_plan);
        cur_plan.heli_trips[h].pop_back();

        for (int j = 0; j < (int)opt.trip.drops.size(); j++) {
            int v_idx = opt.trip.drops[j].village_id - 1;
            rem_meals[v_idx] += (opt.trip.drops[j].p + opt.trip.drops[j].d);
            rem_other[v_idx] += opt.trip.drops[j].o;
        }
    }

    if (!state.timed_out) {
        double next_rem = (h + 1 < H) ? state.prob.D_max : 0.0;
        dfsSearch(state, h + 1, 0, next_rem, cur_obj, rem_meals, rem_other, cur_plan);
    }
}

// Runs Branch and Bound seeded with the greedy solution
inline Plan solveBranchAndBound(const Problem& prob, double time_budget_sec, const std::string& out_file = "") {
    int H = (int)prob.helis.size();
    int V = (int)prob.villages.size();
    Plan greedy = buildGreedyPlan(prob, false);
    EvalResult ge = evaluatePlan(prob, greedy);

    BnBState state(prob);
    state.start_time = std::chrono::steady_clock::now();
    state.time_budget_sec = time_budget_sec;
    state.out_file = out_file;
    if (ge.valid) {
        state.best_plan = greedy;
        state.best_obj = ge.objective;
    } else {
        state.best_plan.heli_trips.assign(H, std::vector<Trip>());
        state.best_obj = 0.0;
    }
    if (!out_file.empty()) savePlan(out_file, state.best_plan);
    if (H == 0 || V == 0 || time_budget_sec <= 0.05) return state.best_plan;

    state.cand_routes.resize(H);
    state.min_round_dist.assign(H, 1e18);
    for (int h = 0; h < H; h++) {
        state.cand_routes[h] = makeRoutes(prob, h);
        Point home = prob.cities[prob.helis[h].home_city - 1];
        for (int v = 0; v < V; v++) {
            state.min_round_dist[h] = std::min(state.min_round_dist[h], 2.0 * dist(home, prob.villages[v].pos));
        }
    }

    std::vector<long long> rem_meals(V), rem_other(V);
    for (int v = 0; v < V; v++) {
        rem_meals[v] = 9LL * prob.villages[v].stranded;
        rem_other[v] = prob.villages[v].stranded;
    }
    Plan cur_plan;
    cur_plan.heli_trips.resize(H);
    dfsSearch(state, 0, 0, prob.D_max, 0.0, rem_meals, rem_other, cur_plan);
    return state.best_plan;
}

#endif
