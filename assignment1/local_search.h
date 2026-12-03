#ifndef LOCAL_SEARCH_H
#define LOCAL_SEARCH_H

#include "cargo.h"
#include "io.h"
#include "types.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <string>
#include <vector>

inline double getElapsedSec(std::chrono::steady_clock::time_point start_time) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
}

// Computes unmet meal and other-supply demands across all villages for a plan
inline void computeRemainingDemands(const Problem& prob, const Plan& plan,
                                    std::vector<long long>& rem_meals,
                                    std::vector<long long>& rem_other) {
    int V = (int)prob.villages.size();
    rem_meals.resize(V);
    rem_other.resize(V);
    for(int v = 0; v < V; v++){
        rem_meals[v] = 9LL * prob.villages[v].stranded;
        rem_other[v] = prob.villages[v].stranded;
    }
    std::vector<long long> drop_p(V, 0), drop_d(V, 0), drop_o(V, 0);
    for (int h = 0; h < (int)plan.heli_trips.size(); h++) {
        for (int t = 0; t < (int)plan.heli_trips[h].size(); t++) {
            const Trip& trip = plan.heli_trips[h][t];
            for (int j = 0; j < (int)trip.drops.size(); j++) {
                int idx = trip.drops[j].village_id - 1;
                drop_p[idx] += trip.drops[j].p;
                drop_d[idx] += trip.drops[j].d;
                drop_o[idx] += trip.drops[j].o;
            }
        }
    }
    for (int v = 0; v < V; v++) {
        long long used_meals = std::min(rem_meals[v], drop_p[v] + drop_d[v]);
        rem_meals[v] -= used_meals;
        rem_other[v] = std::max(0LL, rem_other[v] - drop_o[v]);
    }
}

inline double helicopterUsedDist(const Problem& prob, const Plan& plan, int h) {
    double total = 0.0;
    for(int t = 0; t < (int)plan.heli_trips[h].size(); t++){
        total += tripDistance(prob, h, plan.heli_trips[h][t]);
    }
    return total;
}

inline double routeDistance(const Problem& prob, int h, const std::vector<int>& route) {
    if (route.empty()) return 0.0;
    Point home = prob.cities[prob.helis[h].home_city - 1];
    double d = 0.0;
    Point cur = home;
    for (int i = 0; i < (int)route.size(); i++) {
        Point vp = prob.villages[route[i] - 1].pos;
        d += dist(cur, vp);
        cur = vp;
    }
    return d + dist(cur, home);
}

// Rebuilds the cargo mix of an existing trip against remaining village demands
inline void reoptimizeSingleTrip(const Problem& prob, Plan& plan, int h, int t_idx) {
    std::vector<int> route;
    for (int i = 0; i < (int)plan.heli_trips[h][t_idx].drops.size(); i++) {
        route.push_back(plan.heli_trips[h][t_idx].drops[i].village_id);
    }
    plan.heli_trips[h][t_idx].drops.clear();
    plan.heli_trips[h][t_idx].pick_d = 0;
    plan.heli_trips[h][t_idx].pick_p = 0;
    plan.heli_trips[h][t_idx].pick_o = 0;

    std::vector<long long> rem_meals, rem_other;
    computeRemainingDemands(prob, plan, rem_meals, rem_other);
    Trip rebuilt = buildTripFromRoute(route, rem_meals, rem_other, prob.helis[h].wcap, prob);
    if (!rebuilt.drops.empty()) {
        plan.heli_trips[h][t_idx] = rebuilt;
    } else {
        plan.heli_trips[h].erase(plan.heli_trips[h].begin() + t_idx);
    }
}

// Greedily inserts extra villages into a route while net value improves
inline void extendGreedyRoute(const Problem& prob, int h, double rem_h_dist,
                              const std::vector<long long>& rem_meals,
                              const std::vector<long long>& rem_other,
                              std::vector<int>& route) {
    int V = (int)prob.villages.size();
    Helicopter heli = prob.helis[h];
    while (true) {
        std::vector<long long> base_meals = rem_meals;
        std::vector<long long> base_other = rem_other;
        Trip cur_trip = buildTripFromRoute(route, base_meals, base_other, heli.wcap, prob);
        double cur_val = cur_trip.pick_d * prob.v_d + cur_trip.pick_p * prob.v_p + cur_trip.pick_o * prob.v_o;
        double best_net = cur_val - (heli.F + heli.alpha * tripDistance(prob, h, cur_trip));
        int add_v = -1, add_pos = -1;

        for (int v = 0; v < V; v++) {
            if (rem_meals[v] <= 0 && rem_other[v] <= 0) continue;
            if (std::find(route.begin(), route.end(), v + 1) != route.end()) continue;
            for (int pos = 0; pos <= (int)route.size(); pos++) {
                std::vector<int> cand_route = route;
                cand_route.insert(cand_route.begin() + pos, v + 1);
                double cand_dist = routeDistance(prob, h, cand_route);
                if (cand_dist > heli.dcap - 1e-9 || cand_dist > rem_h_dist - 1e-9) continue;

                std::vector<long long> temp_meals = rem_meals;
                std::vector<long long> temp_other = rem_other;
                Trip cand_trip = buildTripFromRoute(cand_route, temp_meals, temp_other, heli.wcap, prob);
                if (cand_trip.drops.size() != cand_route.size()) continue;

                double val = cand_trip.pick_d * prob.v_d + cand_trip.pick_p * prob.v_p + cand_trip.pick_o * prob.v_o;
                double net = val - (heli.F + heli.alpha * cand_dist);
                if (net > best_net + 1e-9) {
                    best_net = net;
                    add_v = v + 1;
                    add_pos = pos;
                }
            }
        }
        if (add_v == -1) break;
        route.insert(route.begin() + add_pos, add_v);
    }
}

// Constructs an initial greedy plan (by raw net value or value-to-cost efficiency)
inline Plan buildGreedyPlan(const Problem& prob, bool by_efficiency = false) {
    int H = (int)prob.helis.size(), V = (int)prob.villages.size();
    Plan plan;
    plan.heli_trips.resize(H);
    std::vector<long long> rem_meals(V), rem_other(V);
    for(int v = 0; v < V; v++){
        rem_meals[v] = 9LL * prob.villages[v].stranded;
        rem_other[v] = prob.villages[v].stranded;
    }
    std::vector<double> rem_dist(H, prob.D_max);

    while (true) {
        int best_h = -1, best_v = -1;
        double best_score = 0.0;
        for (int h = 0; h < H; h++) {
            Helicopter heli = prob.helis[h];
            Point home = prob.cities[heli.home_city - 1];
            for (int v = 0; v < V; v++) {
                if (rem_meals[v] <= 0 && rem_other[v] <= 0) continue;
                double d_round = 2.0 * dist(home, prob.villages[v].pos);
                if (d_round > heli.dcap - 1e-9 || d_round > rem_dist[h] - 1e-9) continue;
                CargoMix mix = optimizeCargo(heli.wcap, rem_meals[v], rem_other[v], prob);
                double cost = heli.F + heli.alpha * d_round;
                double net = mix.value - cost;
                if (net <= 1e-9) continue;
                double score = by_efficiency ? (net / std::max(1.0, cost)) : net;
                if (score > best_score) {
                    best_score = score;
                    best_h = h;
                    best_v = v + 1;
                }
            }
        }
        if (best_h == -1) break;

        std::vector<int> route(1, best_v);
        extendGreedyRoute(prob, best_h, rem_dist[best_h], rem_meals, rem_other, route);
        Trip final_trip = buildTripFromRoute(route, rem_meals, rem_other, prob.helis[best_h].wcap, prob);
        rem_dist[best_h] -= tripDistance(prob, best_h, final_trip);
        plan.heli_trips[best_h].push_back(final_trip);
    }
    return plan;
}

inline bool moveAddTrip(const Problem& prob, Plan& cand, std::mt19937& rng) {
    int H = (int)prob.helis.size(), V = (int)prob.villages.size();
    int h = rng() % H;
    double rem_d = prob.D_max - helicopterUsedDist(prob, cand, h);
    std::vector<long long> rem_meals, rem_other;
    computeRemainingDemands(prob, cand, rem_meals, rem_other);
    std::vector<int> candidates;
    Point home = prob.cities[prob.helis[h].home_city - 1];
    for (int v = 0; v < V; v++) {
        if (rem_meals[v] <= 0 && rem_other[v] <= 0) continue;
        double d_round = 2.0 * dist(home, prob.villages[v].pos);
        if (d_round <= prob.helis[h].dcap - 1e-9 && d_round <= rem_d - 1e-9) {
            candidates.push_back(v + 1);
        }
    }
    if (candidates.empty()) return false;
    int vid = candidates[rng() % candidates.size()];
    Trip t = buildTripFromRoute({vid}, rem_meals, rem_other, prob.helis[h].wcap, prob);
    if (t.drops.empty()) return false;
    cand.heli_trips[h].push_back(t);
    return true;
}

inline bool moveInsertVillage(const Problem& prob, Plan& cand, std::mt19937& rng) {
    int H = (int)prob.helis.size(), V = (int)prob.villages.size();
    std::vector<int> active_helis;
    for (int h = 0; h < H; h++) {
        if (!cand.heli_trips[h].empty()) active_helis.push_back(h);
    }
    if (active_helis.empty()) return false;
    int h = active_helis[rng() % active_helis.size()];
    int t_idx = rng() % cand.heli_trips[h].size();
    double rem_d = prob.D_max - helicopterUsedDist(prob, cand, h) + tripDistance(prob, h, cand.heli_trips[h][t_idx]);

    std::vector<int> route;
    for (int j = 0; j < (int)cand.heli_trips[h][t_idx].drops.size(); j++) {
        route.push_back(cand.heli_trips[h][t_idx].drops[j].village_id);
    }
    int vid = (rng() % V) + 1;
    if (std::find(route.begin(), route.end(), vid) != route.end()) return false;

    int best_pos = -1;
    double best_d = 1e18;
    for (int pos = 0; pos <= (int)route.size(); pos++) {
        std::vector<int> cand_route = route;
        cand_route.insert(cand_route.begin() + pos, vid);
        double cand_dist = routeDistance(prob, h, cand_route);
        if (cand_dist <= prob.helis[h].dcap - 1e-9 && cand_dist <= rem_d - 1e-9 && cand_dist < best_d) {
            best_d = cand_dist;
            best_pos = pos;
        }
    }
    if (best_pos == -1) return false;
    route.insert(route.begin() + best_pos, vid);
    cand.heli_trips[h][t_idx].drops.clear();
    for (int j = 0; j < (int)route.size(); j++) {
        cand.heli_trips[h][t_idx].drops.push_back({route[j], 0, 0, 0});
    }
    reoptimizeSingleTrip(prob, cand, h, t_idx);
    return true;
}

// Applies remove, drop-village, 2-opt reverse, reoptimize, or reassign-helicopter moves
inline bool moveModifyTrip(const Problem& prob, Plan& cand, int move_type, std::mt19937& rng) {
    int H = (int)prob.helis.size();
    std::vector<std::pair<int, int>> all_trips, multi_trips;
    for (int h = 0; h < H; h++) {
        for (int t = 0; t < (int)cand.heli_trips[h].size(); t++) {
            all_trips.push_back({h, t});
            if (cand.heli_trips[h][t].drops.size() >= 2) {
                multi_trips.push_back({h, t});
            }
        }
    }

    if (move_type == 1 && !all_trips.empty()) {
        std::pair<int, int> pick = all_trips[rng() % all_trips.size()];
        cand.heli_trips[pick.first].erase(cand.heli_trips[pick.first].begin() + pick.second);
        return true;
    }
    if (move_type == 3 && !multi_trips.empty()) {
        std::pair<int, int> pick = multi_trips[rng() % multi_trips.size()];
        std::vector<Drop>& drops = cand.heli_trips[pick.first][pick.second].drops;
        drops.erase(drops.begin() + (rng() % drops.size()));
        reoptimizeSingleTrip(prob, cand, pick.first, pick.second);
        return true;
    }
    if (move_type == 4 && !multi_trips.empty()) {
        std::pair<int, int> pick = multi_trips[rng() % multi_trips.size()];
        std::vector<Drop>& drops = cand.heli_trips[pick.first][pick.second].drops;
        int i = rng() % drops.size(), j = rng() % drops.size();
        if (i == j) return false;
        if (i > j) std::swap(i, j);
        std::reverse(drops.begin() + i, drops.begin() + j + 1);
        return true;
    }
    if (move_type == 5 && !all_trips.empty()) {
        std::pair<int, int> pick = all_trips[rng() % all_trips.size()];
        reoptimizeSingleTrip(prob, cand, pick.first, pick.second);
        return true;
    }
    if (move_type == 6 && !all_trips.empty() && H > 1) {
        std::pair<int, int> pick = all_trips[rng() % all_trips.size()];
        int h2 = rng() % H;
        if (h2 == pick.first) return false;
        Trip moved = cand.heli_trips[pick.first][pick.second];
        cand.heli_trips[pick.first].erase(cand.heli_trips[pick.first].begin() + pick.second);
        double td2 = tripDistance(prob, h2, moved);
        if (td2 <= prob.helis[h2].dcap - 1e-9 && helicopterUsedDist(prob, cand, h2) + td2 <= prob.D_max - 1e-9) {
            cand.heli_trips[h2].push_back(moved);
            reoptimizeSingleTrip(prob, cand, h2, (int)cand.heli_trips[h2].size() - 1);
            return true;
        }
    }
    return false;
}

// Simulated annealing search starting from the better of two greedy baselines
inline Plan solveLocalSearch(const Problem& prob, double time_budget_sec,
                             const std::string& out_file = "", unsigned int seed = 42) {
    auto start_time = std::chrono::steady_clock::now();
    int H = (int)prob.helis.size(), V = (int)prob.villages.size();

    Plan p1 = buildGreedyPlan(prob, false);
    Plan p2 = buildGreedyPlan(prob, true);
    EvalResult e1 = evaluatePlan(prob, p1), e2 = evaluatePlan(prob, p2);

    Plan cur = p1;
    double cur_obj = e1.objective;
    if (e2.valid && (!e1.valid || e2.objective > e1.objective)) {
        cur = p2;
        cur_obj = e2.objective;
    }

    Plan best = cur;
    double best_obj = cur_obj;
    if (!out_file.empty()) savePlan(out_file, best);
    if (H == 0 || V == 0 || time_budget_sec <= 0.05) return best;

    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uni01(0.0, 1.0);
    double T_start = std::max(10.0, std::abs(best_obj) * 0.05), T_end = 0.05;
    int iter = 0, no_improve = 0;

    while (true) {
        if (iter % 64 == 0 && getElapsedSec(start_time) >= time_budget_sec) break;
        iter++;
        double progress = std::min(1.0, getElapsedSec(start_time) / std::max(0.05, time_budget_sec));
        double T = T_start * std::pow(T_end / T_start, progress);

        Plan cand = cur;
        int move_type = rng() % 7;
        bool modified = false;
        if (move_type == 0) {
            modified = moveAddTrip(prob, cand, rng);
        } else if (move_type == 2) {
            modified = moveInsertVillage(prob, cand, rng);
        } else {
            modified = moveModifyTrip(prob, cand, move_type, rng);
        }
        if (!modified) continue;

        EvalResult ev = evaluatePlan(prob, cand, 1e-9);
        if (!ev.valid) continue;

        double delta = ev.objective - cur_obj;
        if (delta >= 0.0 || uni01(rng) < std::exp(delta / std::max(1e-6, T))) {
            cur = cand;
            cur_obj = ev.objective;
            if (cur_obj > best_obj + 1e-9) {
                best = cur;
                best_obj = cur_obj;
                no_improve = 0;
                if (!out_file.empty()) savePlan(out_file, best);
            } else {
                no_improve++;
            }
        } else {
            no_improve++;
        }
        // Reset back to best solution if stuck for too many iterations
        if (no_improve > 3000) {
            cur = best;
            cur_obj = best_obj;
            no_improve = 0;
        }
    }
    return best;
}

#endif
