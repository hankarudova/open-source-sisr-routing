#pragma once

#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <algorithm>
#include <limits>

#include "lib/json.hpp"

using DistanceType = double;
using TimeType = double;

constexpr auto COST_MAX = std::numeric_limits<DistanceType>::max();

struct Matrix {
public:
    Matrix();

    Matrix(size_t dimension);

    DistanceType *operator[](int r) {
        return &data[r * dimension];
    }

    const DistanceType *operator[](int r) const {
        return &data[r * dimension];
    }

    size_t getDimension() const { return dimension; }

private:
    size_t dimension;
    std::vector<DistanceType> data;
};

// Struct representing a node (customer or depot) in the problem instance
struct Node {
    // Node index, starting from 0
    int id = 0;

    // Customers' x coordinate
    double x = 0;

    // Customers' y coordinate
    double y = 0;

    // Customers' demand
    int demand = 0;

    int request_id = 0;

    // Score for team orienteering
    int score = 0;

    // For pickup tasks, the PICKUP index is 0, whereas the DELIVERY sibling gives the index of the corresponding delivery task
    // For delivery tasks, the PICKUP index gives the index of the corresponding pickup task
    int pickup_sibling = 0;
    int delivery_sibling = 0;

    // TW start
    TimeType service_start = 0;

    // TW end
    TimeType service_end = 0;

    // Service time
    TimeType service_length = 0;

    DistanceType knn_2_dist_score = 0;
    DistanceType knn_5_dist_score = 0;

    bool isPickup() const { return demand > 0; }
    bool isDelivery() const { return demand < 0; }
    bool isDepot() const { return demand == 0; }
};

// Class representing a problem instance for a vehicle routing problem
class ProblemInstance {
public:
    // Miscellaneous information from the input files
    std::string name;

    // Total number of nodes
    int dimension;

    // Number of vehicles
    int vehicles;

    // Number of customers
    int customer_count;

    // Node index of the start depot
    int start_depot_index;

    // Node index of the end depot
    int end_depot_index;

    // Vehicle capacity
    int capacity;

    // Vector of all nodes (customers and depot)
    std::vector<Node> nodes;

    // Distance matrix between nodes
    Matrix distance_matrix;

    // Adjacency matrix between nodes (used by the SISRs algorithm)
    std::vector<std::vector<int> > adjacency_matrix;

    int max_possible_score;

    bool isDepot(int i) const { return i == start_depot_index || i == end_depot_index; }

    // Basic command line print
    void print() const;

    ProblemInstance();
};

void print_nodes(const std::vector<Node> &nodes, const std::string &label);
