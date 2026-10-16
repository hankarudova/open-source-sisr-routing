#include "model/Route.hpp"
#include "model/ProblemInstance.hpp"


Route::Route()
    : cost(0), score(0), ruined(false)
{
}

void Route::updateRouteCost(const ProblemInstance &p)
{
    cost = 0;
    if (customers.empty())
    {
        return;
    }

    // Distances from the depot to the first and last served customers
    cost += p.distance_matrix[p.start_depot_index][customers.front()];
    cost += p.distance_matrix[customers.back()][p.end_depot_index];

    // Distances between the running customers
    for (int j = 0; j < customers.size() - 1; ++j)
    {
        cost += p.distance_matrix[customers[j]][customers[j + 1]];
    }
}

void Route::updateRouteVariables(const ProblemInstance &p, int pos_index_pickup, int pos_index_delivery)
{
    if (customers.empty())
    {
        return;
    }

    int customers_count = customers.size();

    int begin = 1;
    if (pos_index_pickup == 0 || pos_index_pickup == -1)
    {
        earliest_departures[0] = std::max(p.nodes[customers[0]].service_start, p.distance_matrix[p.start_depot_index][customers[0]]) + p.nodes[customers[0]].service_length;
        demands[0] = p.nodes[customers[0]].demand;
        begin = 1;
    }
    else
    {
        begin = pos_index_pickup;
    }

    for (int j = begin; j < customers_count; ++j)
    {
        earliest_departures[j] = std::max(earliest_departures[j - 1] + p.distance_matrix[customers[j - 1]][customers[j]],
                                          p.nodes[customers[j]].service_start) +
                                 p.nodes[customers[j]].service_length;
    }
    for (int i = begin; i < customers_count; ++i)
    {
        demands[i] = demands[i - 1] + p.nodes[customers[i]].demand;
    }

    begin = customers_count - 2;
    if (pos_index_delivery == customers_count - 1 || pos_index_delivery == -1)
    {
        latest_arrivals[customers_count] = p.nodes[p.end_depot_index].service_end;
        latest_arrivals[customers_count - 1] = std::min(latest_arrivals[customers_count] - p.distance_matrix[customers[customers_count - 1]][p.end_depot_index] - p.nodes[customers[customers_count - 1]].service_length, p.nodes[customers[customers_count - 1]].service_end);

        begin = customers_count - 2;
    }
    else
    {
        begin = pos_index_delivery;
    }

    for (int j = begin; j >= 0; --j)
    {
        latest_arrivals[j] = std::min(latest_arrivals[j + 1] - p.distance_matrix[customers[j]][customers[j + 1]] - p.nodes[customers[j]].service_length,
                                      p.nodes[customers[j]].service_end);
    }
}

void Route::print(const ProblemInstance &p, std::ostream &out)
{
    out << "score: " << score << " cost: " << cost << " ruined: " << ruined << std::endl;

    out << "customers: ";
    for (int customer : customers)
    {
        out << customer << ", ";
    }
    out << std::endl << "demands: ";
    for (int demand : demands)
    {
        out << demand << ", ";
    }
    out << std::endl << "starts: ";
    for (int customer : customers)
    {
        out << p.nodes[customer].service_start << ", ";
    }
    out << std::endl << "ends: ";
    for (int customer : customers)
    {
        out << p.nodes[customer].service_end << ", ";
    }
    out << std::endl << "durations: ";
    for (int customer : customers)
    {
        out << p.nodes[customer].service_length << ", ";
    }
    out << std::endl << "distances: ";
    for (int i = 0; i < customers.size() - 1; ++i)
    {
        out << p.distance_matrix[customers[i]][customers[i + 1]] << " " << customers[i] << " " << customers[i + 1] << ", ";
    }
    out << std::endl << "earliest dep: ";
    for (int i = 0; i < customers.size(); ++i)
    {
        out << earliest_departures[i] << ", ";
    }
    out << std::endl << "latest arr: ";
    for (int i = 0; i < customers.size() + 1; ++i)
    {
        out << latest_arrivals[i] << ", ";
    }
    out << std::endl << "scores: ";
    for (int customer : customers)
    {
        out << p.nodes[customer].score << ", ";
    }
    out << std::endl;
}
