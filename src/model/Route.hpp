#pragma once

#include "model/ProblemInstance.hpp"

// Class representing a single route (tour) of a solution
// Contains sequence of customers and additional statistics (cost, demand)
class Route
{
public:
    Route();

    // Served customers in order
    std::vector<int> customers;

    // Value of latest possible arrival, while still maintaining feasibility
    // Calculated in advance as a push-forward global variable for each customer
    std::vector<TimeType> latest_arrivals;

    // Value of earliest possible departure, while still maintaining feasibility
    // Calculated in advance as a push-forward global variable for each customer
    std::vector<TimeType> earliest_departures;

    // Value of current capacity at a given position in a route
    std::vector<int> demands;

    // Total cost of the route
    DistanceType cost;

    // Total score of the route
    int score;

    // Flag whether route was changed during an iteration step
    bool ruined;

    // Recalculate cost of the whole route
    void updateRouteCost(const ProblemInstance &p);

    // Recalculate the push-forward variables of TW constraint
    void updateRouteVariables(const ProblemInstance &p, int pos_index_pickup, int pos_index_delivery);

    // Basic command line print
    void print(const ProblemInstance &p, std::ostream &out = std::cout);
};