#pragma once

#include "model/ProblemInstance.hpp"
#include "model/Route.hpp"

// Class containing a solution: vehicle routes plus any unserved customers
class Solution
{
public:
    // Basic constructor, requires a valid problem instance
    Solution(ProblemInstance &p);

    // Deep copy
    Solution(const Solution &other);

    // Copy assignment
    Solution &operator=(const Solution &other);

    // Solution cost - sum of costs of all routes
    DistanceType total_cost;

    // Solution score - sum of scores of all routes
    int total_score;

    // Problem instance which is solved by this solution
    ProblemInstance &problem;

    // Set of vehicle routes in the solution
    std::vector<Route> routes;

    // How many vehicles (non-empty routes) are actually used by the solution.
    // Usually should be used instead of routes.size()
    int routes_count;

    // Mapping from a customer to their route
    std::vector<int> customer_to_route;

    // Customers that are not served by any route (allowed, the score of their requests is not collected)
    std::vector<int> absent_customers;
    // Inserts a customer into an existing route
    void insertIntoRoute(int route_index, int pickup, int pickup_position, int delivery, int delivery_position, DistanceType insertion_cost);

    // Removes whole route
    void removeFromRouteAll(int route_index);

    // Removes customers from an existing route.
    // Caller contract: removed_customers must contain both nodes of any pickup/delivery pair,
    // otherwise the score bookkeeping (which only credits pickups) drifts.
    void removeFromRoute(int route_index, const std::vector<int> &removed_customers);

    // Remove empty routes from solution and reset "ruined" flag
    void resetRoutes();

    // Basic command line print
    void print(std::ostream &out = std::cout);
};