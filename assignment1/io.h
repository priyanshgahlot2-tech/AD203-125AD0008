#ifndef IO_H
#define IO_H

#include "types.h"
#include <algorithm>
#include <fstream>
#include <string>
#include <vector>

struct EvalResult {
    bool valid;
    double objective;
    double total_value;
    double total_cost;
    std::string error;
};

// Reads problem parameters, cities, villages, and helicopters from input file
inline bool loadProblem(const std::string& filename, Problem& prob, std::string& err) {
    std::ifstream in(filename);
    if(!in){
        err = "Cannot open input file";
        return false;
    }
    if (!(in >> prob.time_limit_min >> prob.D_max)) {
        err = "Failed to read header";
        return false;
    }
    if (!(in >> prob.w_d >> prob.v_d >> prob.w_p >> prob.v_p >> prob.w_o >> prob.v_o)) {
        err = "Failed to read packet info";
        return false;
    }

    int C = 0;
    if (!(in >> C) || C < 1) {
        err = "Invalid city count";
        return false;
    }
    prob.cities.resize(C);
    for(int i = 0; i < C; i++){
        if (!(in >> prob.cities[i].x >> prob.cities[i].y)) {
            err = "Failed to read city";
            return false;
        }
    }

    int V = 0;
    if (!(in >> V) || V < 0) {
        err = "Invalid village count";
        return false;
    }
    prob.villages.resize(V);
    for(int i = 0; i < V; i++){
        prob.villages[i].id = i + 1;
        if (!(in >> prob.villages[i].pos.x >> prob.villages[i].pos.y >> prob.villages[i].stranded)) {
            err = "Failed to read village";
            return false;
        }
    }

    int H = 0;
    if (!(in >> H) || H < 0) {
        err = "Invalid helicopter count";
        return false;
    }
    prob.helis.resize(H);
    for (int i = 0; i < H; i++) {
        prob.helis[i].id = i + 1;
        if (!(in >> prob.helis[i].home_city >> prob.helis[i].wcap >> prob.helis[i].dcap
                   >> prob.helis[i].F >> prob.helis[i].alpha)) {
            err = "Failed to read helicopter";
            return false;
        }
        if (prob.helis[i].home_city < 1 || prob.helis[i].home_city > C) {
            err = "Invalid home city";
            return false;
        }
    }
    return true;
}

// Total distance for a single trip starting and ending at home city
inline double tripDistance(const Problem& prob, int heli_idx, const Trip& trip) {
    if (trip.drops.empty()) return 0.0;
    Point home = prob.cities[prob.helis[heli_idx].home_city - 1];
    double d = 0.0;
    Point cur = home;
    for(int i = 0; i < (int)trip.drops.size(); i++){
        Point vp = prob.villages[trip.drops[i].village_id - 1].pos;
        d += dist(cur, vp);
        cur = vp;
    }
    d += dist(cur, home);
    return d;
}

// Validates a single trip's weight, drop totals, and distance limit
inline bool checkTrip(const Problem& prob, int h, const Trip& trip, double eps,
                      std::vector<long long>& drop_d, std::vector<long long>& drop_p,
                      std::vector<long long>& drop_o, double& trip_dist, std::string& error) {
    Helicopter heli = prob.helis[h];
    int V = (int)prob.villages.size();
    if(trip.drops.empty()){
        error = "Trip visits 0 villages";
        return false;
    }
    if(trip.pick_d < 0 || trip.pick_p < 0 || trip.pick_o < 0){
        error = "Negative pickup";
        return false;
    }
    double weight = trip.pick_d * prob.w_d + trip.pick_p * prob.w_p + trip.pick_o * prob.w_o;
    if(weight > heli.wcap + eps){
        error = "Weight capacity exceeded";
        return false;
    }

    long long sum_d = 0, sum_p = 0, sum_o = 0;
    for(int j = 0; j < (int)trip.drops.size(); j++){
        Drop dr = trip.drops[j];
        if(dr.village_id < 1 || dr.village_id > V || dr.d < 0 || dr.p < 0 || dr.o < 0){
            error = "Invalid drop entry";
            return false;
        }
        sum_d += dr.d;
        sum_p += dr.p;
        sum_o += dr.o;
        drop_d[dr.village_id - 1] += dr.d;
        drop_p[dr.village_id - 1] += dr.p;
        drop_o[dr.village_id - 1] += dr.o;
    }
    if(sum_d > trip.pick_d || sum_p > trip.pick_p || sum_o > trip.pick_o){
        error = "Dropped more than picked up";
        return false;
    }
    trip_dist = tripDistance(prob, h, trip);
    if(trip_dist > heli.dcap + eps){
        error = "Trip distance exceeded";
        return false;
    }
    return true;
}

// Checks all plan constraints and computes net objective value
inline EvalResult evaluatePlan(const Problem& prob, const Plan& plan, double eps = 1e-7) {
    EvalResult res = {false, -1e18, 0.0, 0.0, ""};
    int H = (int)prob.helis.size();
    int V = (int)prob.villages.size();
    if((int)plan.heli_trips.size() != H){
        res.error = "Helicopter count mismatch";
        return res;
    }

    std::vector<long long> drop_d(V, 0), drop_p(V, 0), drop_o(V, 0);
    double total_cost = 0.0;

    for(int h = 0; h < H; h++){
        Helicopter heli = prob.helis[h];
        double total_heli_dist = 0.0;
        for(int t = 0; t < (int)plan.heli_trips[h].size(); t++){
            double td = 0.0;
            if(!checkTrip(prob, h, plan.heli_trips[h][t], eps, drop_d, drop_p, drop_o, td, res.error)){
                return res;
            }
            total_heli_dist += td;
            total_cost += heli.F + heli.alpha * td;
        }
        if(total_heli_dist > prob.D_max + eps){
            res.error = "D_max exceeded";
            return res;
        }
    }

    // Credit higher-value wet meals first up to the 9*stranded cap
    double total_val = 0.0;
    for(int v = 0; v < V; v++){
        long long meal_cap = 9LL * prob.villages[v].stranded;
        long long other_cap = prob.villages[v].stranded;
        long long cred_p = std::min(drop_p[v], meal_cap);
        long long cred_d = std::min(drop_d[v], meal_cap - cred_p);
        long long cred_o = std::min(drop_o[v], other_cap);
        total_val += cred_p * prob.v_p + cred_d * prob.v_d + cred_o * prob.v_o;
    }

    res.valid = true;
    res.total_value = total_val;
    res.total_cost = total_cost;
    res.objective = total_val - total_cost;
    return res;
}

// Writes the plan in the required output format
inline bool savePlan(const std::string& filename, const Plan& plan) {
    std::ofstream out(filename);
    if(!out) return false;
    int H = (int)plan.heli_trips.size();
    for(int h = 0; h < H; h++){
        out << (h + 1) << " " << plan.heli_trips[h].size() << "\n";
        for(int t = 0; t < (int)plan.heli_trips[h].size(); t++){
            const Trip& trip = plan.heli_trips[h][t];
            out << trip.pick_d << " " << trip.pick_p << " " << trip.pick_o << " " << trip.drops.size();
            for(int j = 0; j < (int)trip.drops.size(); j++){
                out << " " << trip.drops[j].village_id << " "
                    << trip.drops[j].d << " " << trip.drops[j].p << " " << trip.drops[j].o;
            }
            out << "\n";
        }
        out << -1 << "\n";
    }
    return true;
}

// Loads a saved plan file back into memory (used by validator and tests)
inline bool loadPlan(const std::string& filename, int H, Plan& plan, std::string& err) {
    std::ifstream in(filename);
    if(!in){
        err = "Cannot open output file";
        return false;
    }
    plan.heli_trips.assign(H, std::vector<Trip>());
    for(int h = 0; h < H; h++){
        int hid = 0, num_trips = 0;
        if (!(in >> hid >> num_trips) || hid != h + 1 || num_trips < 0) {
            err = "Invalid helicopter header";
            return false;
        }
        plan.heli_trips[h].resize(num_trips);
        for(int t = 0; t < num_trips; t++){
            Trip& trip = plan.heli_trips[h][t];
            int k = 0;
            if (!(in >> trip.pick_d >> trip.pick_p >> trip.pick_o >> k) || k < 0) {
                err = "Invalid trip header";
                return false;
            }
            trip.drops.resize(k);
            for (int j = 0; j < k; j++) {
                if (!(in >> trip.drops[j].village_id >> trip.drops[j].d >> trip.drops[j].p >> trip.drops[j].o)) {
                    err = "Invalid drop entry";
                    return false;
                }
            }
        }
        int end_mark = 0;
        if (!(in >> end_mark) || end_mark != -1) {
            err = "Missing -1";
            return false;
        }
    }
    std::string extra;
    if (in >> extra) {
        err = "Extra tokens at end";
        return false;
    }
    return true;
}

#endif
