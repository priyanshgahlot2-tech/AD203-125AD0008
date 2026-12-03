#ifndef ASTAR_H
#define ASTAR_H

#include "bnb.h"
#include "cargo.h"
#include "io.h"
#include "local_search.h"
#include "types.h"
#include <algorithm>
#include <chrono>
#include <queue>
#include <string>
#include <vector>

struct AStarNode {
    int h;
    int min_route_idx;
    double rem_dist;
    double g, f;
    std::vector<long long> rem_meals;
    std::vector<long long> rem_other;
    Plan plan;

    bool operator<(const AStarNode& other) const {
        return f < other.f;
    }
};

// Generates child states from the current A* node (add a trip or move to next helicopter)
inline void expandAStarNode(const Problem& prob, const AStarNode& cur,
                            const std::vector<std::vector<RouteOption>>& cand_routes,
                            const std::vector<double>& min_round_dist,
                            double h_weight, double best_obj, size_t max_q,
                            std::priority_queue<AStarNode>& pq) {
    int H = (int)prob.helis.size();
    const std::vector<RouteOption>& routes = cand_routes[cur.h];

    for (int r_idx = cur.min_route_idx; r_idx < (int)routes.size(); r_idx++) {
        const RouteOption& cr = routes[r_idx];
        if(cr.distance > cur.rem_dist - 1e-9) continue;

        std::vector<long long> next_meals = cur.rem_meals;
        std::vector<long long> next_other = cur.rem_other;
        Trip trip = buildTripFromRoute(cr.villages, next_meals, next_other, prob.helis[cur.h].wcap, prob);
        if(trip.drops.empty()) continue;

        double val = trip.pick_d * prob.v_d + trip.pick_p * prob.v_p + trip.pick_o * prob.v_o;
        double net = val - cr.cost;
        if(net <= 1e-9) continue;

        double next_g = cur.g + net;
        double next_rem = cur.rem_dist - cr.distance;
        double ub = getUpperBound(prob, cur.h, next_rem, next_meals, next_other, min_round_dist);
        if (next_g + ub > best_obj + 1e-9 && pq.size() < max_q) {
            AStarNode next_node;
            next_node.h = cur.h;
            next_node.min_route_idx = r_idx;
            next_node.rem_dist = next_rem;
            next_node.g = next_g;
            next_node.f = next_g + h_weight * ub;
            next_node.rem_meals = next_meals;
            next_node.rem_other = next_other;
            next_node.plan = cur.plan;
            next_node.plan.heli_trips[cur.h].push_back(trip);
            pq.push(next_node);
        }
    }

    if (pq.size() < max_q) {
        int next_h = cur.h + 1;
        double next_rem = (next_h < H) ? prob.D_max : 0.0;
        double ub = getUpperBound(prob, next_h, next_rem, cur.rem_meals, cur.rem_other, min_round_dist);
        if (cur.g + ub > best_obj + 1e-9) {
            AStarNode skip_node;
            skip_node.h = next_h;
            skip_node.min_route_idx = 0;
            skip_node.rem_dist = next_rem;
            skip_node.g = cur.g;
            skip_node.f = cur.g + h_weight * ub;
            skip_node.rem_meals = cur.rem_meals;
            skip_node.rem_other = cur.rem_other;
            skip_node.plan = cur.plan;
            pq.push(skip_node);
        }
    }
}

// Best-first A* search using the same upper bound as BnB, seeded with greedy plan
inline Plan solveAStar(const Problem& prob, double time_budget_sec,
                       const std::string& out_file = "", double h_weight = 1.0) {
    auto start_time = std::chrono::steady_clock::now();
    int H = (int)prob.helis.size(), V = (int)prob.villages.size();

    Plan best_plan = buildGreedyPlan(prob, false);
    EvalResult ge = evaluatePlan(prob, best_plan);
    double best_obj = 0.0;
    if(ge.valid){
        best_obj = ge.objective;
    } else {
        best_plan.heli_trips.assign(H, std::vector<Trip>());
    }
    if (!out_file.empty()) savePlan(out_file, best_plan);
    if (H == 0 || V == 0 || time_budget_sec <= 0.05) return best_plan;

    std::vector<std::vector<RouteOption>> cand_routes(H);
    std::vector<double> min_round_dist(H, 1e18);
    for (int h = 0; h < H; h++) {
        cand_routes[h] = makeRoutes(prob, h);
        Point home = prob.cities[prob.helis[h].home_city - 1];
        for (int v = 0; v < V; v++) {
            min_round_dist[h] = std::min(min_round_dist[h], 2.0 * dist(home, prob.villages[v].pos));
        }
    }

    AStarNode root;
    root.h = 0;
    root.min_route_idx = 0;
    root.rem_dist = prob.D_max;
    root.g = 0.0;
    root.rem_meals.resize(V);
    root.rem_other.resize(V);
    for(int v = 0; v < V; v++){
        root.rem_meals[v] = 9LL * prob.villages[v].stranded;
        root.rem_other[v] = prob.villages[v].stranded;
    }
    root.plan.heli_trips.resize(H);
    root.f = h_weight * getUpperBound(prob, 0, prob.D_max, root.rem_meals, root.rem_other, min_round_dist);

    std::priority_queue<AStarNode> pq;
    pq.push(root);
    const size_t MAX_QUEUE_SIZE = 50000;
    long long steps = 0;

    while (!pq.empty()) {
        steps++;
        if (steps % 256 == 0 && getElapsedSec(start_time) >= time_budget_sec) break;
        AStarNode cur = pq.top();
        pq.pop();

        if (cur.g > best_obj + 1e-9) {
            best_obj = cur.g;
            best_plan = cur.plan;
            if (!out_file.empty()) savePlan(out_file, best_plan);
        }
        if (cur.f <= best_obj + 1e-9 || cur.h >= H) {
            if (h_weight <= 1.0 + 1e-9) break;
            continue;
        }
        expandAStarNode(prob, cur, cand_routes, min_round_dist, h_weight, best_obj, MAX_QUEUE_SIZE, pq);
    }
    return best_plan;
}

#endif
