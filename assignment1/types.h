#ifndef TYPES_H
#define TYPES_H

#include <cmath>
#include <vector>


struct Point {
    double x;
    double y;
};

inline double dist(Point a, Point b) {
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

struct Village {
    int id;
    Point pos;
    long long stranded;
};

struct Helicopter {
    int id;
    int home_city;
    double wcap;
    double dcap;
    double F;
    double alpha;
};

struct Problem {
    double time_limit_min;
    double D_max;
    double w_d, v_d;
    double w_p, v_p;
    double w_o, v_o;
    std::vector<Point> cities;
    std::vector<Village> villages;
    std::vector<Helicopter> helis;
};

struct Drop {
    int village_id;
    long long d;
    long long p;
    long long o;
};

struct Trip {
    long long pick_d;
    long long pick_p;
    long long pick_o;
    std::vector<Drop> drops;
};

struct Plan {
    std::vector<std::vector<Trip>> heli_trips;
};

#endif
