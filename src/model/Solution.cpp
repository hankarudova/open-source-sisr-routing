#include "util/Validators.hpp"
#include "model/Solution.hpp"
#include "model/Route.hpp"
#include "util/Logging.hpp"
#include "model/ProblemInstance.hpp"

Solution::Solution(ProblemInstance &p)
    : total_cost(0.0f), total_score(0), problem(p), routes_count(0), customer_to_route(p.dimension, -1)
{
}

Solution::Solution(const Solution &other)
    : total_cost(other.total_cost),
      total_score(other.total_score),
      problem(other.problem),
      routes(other.routes),
      routes_count(other.routes_count),
      customer_to_route(other.customer_to_route),
      absent_customers(other.absent_customers)
{
}

Solution &Solution::operator=(const Solution &other)
{
    if (this == &other)
        return *this;

    total_cost = other.total_cost;
    total_score = other.total_score;
    // Note: problem is a reference to a shared ProblemInstance, not reassignable
    absent_customers = other.absent_customers;
    routes = other.routes;
    routes_count = other.routes_count;
    customer_to_route = other.customer_to_route;

    return *this;
}

void Solution::insertIntoRoute(int route_index, int pickup, int pickup_position, int delivery, int delivery_position, DistanceType insertion_cost)
{
    auto &route = routes[route_index];
    bool was_empty = route.customers.empty();

    route.customers.insert(route.customers.begin() + delivery_position, delivery);
    route.customers.insert(route.customers.begin() + pickup_position, pickup);
    route.earliest_departures.insert(route.earliest_departures.begin() + delivery_position, 0);
    route.earliest_departures.insert(route.earliest_departures.begin() + pickup_position, 0);
    route.latest_arrivals.insert(route.latest_arrivals.begin() + delivery_position, 0);
    route.latest_arrivals.insert(route.latest_arrivals.begin() + pickup_position, 0);
    route.cost += insertion_cost;
    total_cost += insertion_cost;

    total_score += problem.nodes[pickup].score;
    route.score += problem.nodes[pickup].score;

    route.demands.insert(route.demands.begin() + delivery_position, 0);
    route.demands.insert(route.demands.begin() + pickup_position, 0);
    customer_to_route[pickup] = route_index;
    customer_to_route[delivery] = route_index;
    route.updateRouteVariables(problem, pickup_position, delivery_position + 1);

    if (was_empty) ++routes_count;

    VALIDATE_ROUTE_SCORE(problem, route, __func__);
    VALIDATE_TOTAL_SCORE(problem, *this, __func__);
    VALIDATE_ROUTE_COST(problem, route, __func__);
    VALIDATE_TOTAL_COST(problem, *this, __func__);
    VALIDATE_ROUTE_FEASIBILITY(problem, route, __func__);
}

void Solution::removeFromRouteAll(int route_index)
{
    auto &route = routes[route_index];

    total_cost -= route.cost;
    route.cost = 0;
    total_score -= route.score;
    route.score = 0;

    --routes_count;

    for (int customer : route.customers)
    {
        absent_customers.push_back(customer);
        customer_to_route[customer] = -1;
    }
    route.customers.clear();

    VALIDATE_ROUTE_SCORE(problem, route, __func__);
    VALIDATE_TOTAL_SCORE(problem, *this, __func__);
    VALIDATE_ROUTE_COST(problem, route, __func__);
    VALIDATE_TOTAL_COST(problem, *this, __func__);
}


void Solution::removeFromRoute(int route_index, const std::vector<int> &removed_customers)
{
    if (removed_customers.empty())
    {
        return;
    }

    auto &route = routes[route_index];

    if (route.customers.size() == removed_customers.size())
    {
        removeFromRouteAll(route_index);
        return;
    }

    total_cost -= route.cost;

    int score_delta = 0;

    for (int customer : removed_customers)
    {
        if (problem.nodes[customer].score > 0) // Only pickups! Never deliveries!
        {
            score_delta += problem.nodes[customer].score;
        }
        route.customers.erase(std::remove(route.customers.begin(), route.customers.end(), customer), route.customers.end());
        absent_customers.push_back(customer);
        customer_to_route[customer] = -1;
    }
    route.earliest_departures.resize(route.customers.size());
    route.latest_arrivals.resize(route.customers.size() + 1);
    route.demands.resize(route.customers.size());

    route.updateRouteCost(problem);

    route.updateRouteVariables(problem, -1, -1);
    total_cost += route.cost;

    route.score -= score_delta;
    total_score -= score_delta;

    VALIDATE_ROUTE_SCORE(problem, route, __func__);
    VALIDATE_TOTAL_SCORE(problem, *this, __func__);
    VALIDATE_ROUTE_COST(problem, route, __func__);
    VALIDATE_TOTAL_COST(problem, *this, __func__);
}

void Solution::resetRoutes()
{
    // Reset ruined flag
    for (int i = 0; i < routes.size(); ++i)
    {
        routes[i].ruined = false;
    }

    if (routes.size() == routes_count)
    {
        // nothing to clear
        return;
    }

    std::vector<Route> cleared_routes;

    int j = -1;
    for (const Route &route : routes)
    {
        ++j;
        // Skip empty routes
        if (route.customers.empty())
        {
            continue;
        }

        cleared_routes.push_back(route);

        // Update the mapping
        for (int customer : route.customers)
        {
            customer_to_route[customer] = cleared_routes.size() - 1;
        }
    }
    routes = cleared_routes;

    // Sanity check whether the number is correct
    if (routes.size() != routes_count)
    {
        throw std::runtime_error("Routes count corrupted");
    }

    // Recalculate all costs to avoid accumulation of floating point inaccuracy in distance by removing and inserting customers all over again
    total_cost = 0;
    total_score = 0;
    for (Route &route : routes)
    {
        route.updateRouteCost(problem);
        total_cost += route.cost;
        total_score += route.score;
        VALIDATE_ROUTE_SCORE(problem, route, __func__);
        VALIDATE_ROUTE_COST(problem, route, __func__);
        VALIDATE_ROUTE_VARIABLES(problem, route, __func__);
    }
    VALIDATE_TOTAL_SCORE(problem, *this, __func__);
    VALIDATE_TOTAL_COST(problem, *this, __func__);
    VALIDATE_SOLUTION_CONSISTENCY(problem, *this, __func__);

}

void Solution::print(std::ostream &out)
{
    out << "Solution uses " << routes.size()
            << " but actually non empty is " << routes_count
            << " routes, total collected score " << total_score
            << ", with total cost " << total_cost
            << std::endl;


    for (int j = 0; j < routes.size(); ++j)
    {
        out << "[" << j << "] ";
        Route &route = routes[j];
        if (route.customers.empty())
        {
            out << "This route is currently empty" << std::endl;
        }
        else
        {
            route.print(problem, out);
        }
    }
    out << "Absent customers: ";
    if (absent_customers.size() == 0)
    {
        out << "none";
    }
    for (int i = 0; i < absent_customers.size(); ++i)
    {
        out << absent_customers[i] << ", ";
    }
    out << std::endl << "Customer_to_route mapping: ";
    for (int i = 0; i < customer_to_route.size(); ++i)
    {
        out << i << " - " << customer_to_route[i] << ", ";
    }
    out << std::endl
        << std::endl;
}