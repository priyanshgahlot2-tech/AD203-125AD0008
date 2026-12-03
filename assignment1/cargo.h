#ifndef CARGO_H
#define CARGO_H

#include "types.h"
#include <algorithm>
#include <cmath>
#include <vector>

struct CargoMix {
    long long d, p, o;
    double value;
};

// Floors w / unit_w safely to avoid floating-point overshoot
inline long long safeFloorCount(double w, double unit_w) {
    if(unit_w <= 0.0) return 0;
    long long cnt = (long long)std::floor((w + 1e-12) / unit_w);
    while(cnt > 0 && cnt * unit_w > w + 1e-12) cnt--;
    if(cnt < 0) return 0;
    return cnt;
}

// Greedily fills cargo in a given priority order (other vs meals, wet vs dry)
inline CargoMix fillOrder(double wcap, long long rem_meals, long long rem_other,
                          const Problem& prob, bool other_first, bool prefer_wet) {
    CargoMix res = {0, 0, 0, 0.0};
    double rem_w = wcap;
    long long meals_left = rem_meals;

    if (other_first && rem_other > 0 && prob.w_o > 0.0) {
        res.o = std::min(rem_other, safeFloorCount(rem_w, prob.w_o));
        rem_w -= res.o * prob.w_o;
    }

    if (meals_left > 0) {
        if (prefer_wet) {
            res.p = std::min(meals_left, safeFloorCount(rem_w, prob.w_p));
            rem_w -= res.p * prob.w_p;
            meals_left -= res.p;
            res.d = std::min(meals_left, safeFloorCount(rem_w, prob.w_d));
            rem_w -= res.d * prob.w_d;
        } else {
            res.d = std::min(meals_left, safeFloorCount(rem_w, prob.w_d));
            rem_w -= res.d * prob.w_d;
            // Upgrade dry meals to wet meals if extra weight allows
            if (res.d > 0 && prob.w_p > prob.w_d && prob.v_p > prob.v_d) {
                double diff_w = prob.w_p - prob.w_d;
                long long upgrade = std::min(res.d, safeFloorCount(rem_w, diff_w));
                res.d -= upgrade;
                res.p += upgrade;
                rem_w -= upgrade * diff_w;
            }
        }
    }

    if (!other_first && rem_other > 0 && prob.w_o > 0.0) {
        res.o = std::min(rem_other, safeFloorCount(rem_w, prob.w_o));
        rem_w -= res.o * prob.w_o;
    }

    while (res.d * prob.w_d + res.p * prob.w_p + res.o * prob.w_o > wcap + 1e-11) {
        if (res.o > 0) res.o--;
        else if (res.p > 0) res.p--;
        else if (res.d > 0) res.d--;
        else break;
    }

    res.value = res.d * prob.v_d + res.p * prob.v_p + res.o * prob.v_o;
    return res;
}

// Tests all 4 fill orderings and returns the highest-value cargo mix
inline CargoMix optimizeCargo(double wcap, long long rem_meals, long long rem_other, const Problem& prob) {
    CargoMix best = {0, 0, 0, 0.0};
    if(wcap <= 0.0 || (rem_meals <= 0 && rem_other <= 0)) return best;
    for(int other_first = 0; other_first <= 1; other_first++){
        for(int prefer_wet = 0; prefer_wet <= 1; prefer_wet++){
            CargoMix cand = fillOrder(wcap, rem_meals, rem_other, prob, other_first == 1, prefer_wet == 1);
            if(cand.value > best.value + 1e-12) best = cand;
        }
    }
    return best;
}

// Builds a Trip along route and updates remaining village demands
inline Trip buildTripFromRoute(const std::vector<int>& route,
                               std::vector<long long>& rem_meals,
                               std::vector<long long>& rem_other,
                               double wcap, const Problem& prob) {
    long long cap_meals = 0, cap_other = 0;
    for(int i = 0; i < (int)route.size(); i++){
        int idx = route[i] - 1;
        cap_meals += rem_meals[idx];
        cap_other += rem_other[idx];
    }

    CargoMix mix = optimizeCargo(wcap, cap_meals, cap_other, prob);
    Trip trip = {0, 0, 0, {}};
    long long left_d = mix.d, left_p = mix.p, left_o = mix.o;

    for (int i = 0; i < (int)route.size(); i++) {
        int vid = route[i];
        int idx = vid - 1;
        long long drop_p = std::min(left_p, rem_meals[idx]);
        left_p -= drop_p;
        rem_meals[idx] -= drop_p;

        long long drop_d = std::min(left_d, rem_meals[idx]);
        left_d -= drop_d;
        rem_meals[idx] -= drop_d;

        long long drop_o = std::min(left_o, rem_other[idx]);
        left_o -= drop_o;
        rem_other[idx] -= drop_o;

        if(drop_d > 0 || drop_p > 0 || drop_o > 0){
            trip.drops.push_back({vid, drop_d, drop_p, drop_o});
            trip.pick_d += drop_d;
            trip.pick_p += drop_p;
            trip.pick_o += drop_o;
        }
    }
    return trip;
}

#endif
