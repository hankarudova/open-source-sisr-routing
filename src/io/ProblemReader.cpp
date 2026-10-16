#include "io/ProblemReader.hpp"

#include "model/ProblemInstance.hpp"
#include "util/Logging.hpp"

#include <cmath>

// For each node sort all other nodes based on their distance
static void computeAdjacencyMatrix(ProblemInstance &instance) {
    instance.adjacency_matrix.resize(instance.dimension);

    for (int i = 0; i < instance.dimension; ++i) {
        std::vector<std::pair<DistanceType, int> > distances;

        for (int j = 0; j < instance.dimension; ++j) {
            distances.push_back(std::make_pair(instance.distance_matrix[i][j], j));
        }

        std::sort(distances.begin(), distances.end());

        instance.adjacency_matrix[i].resize(distances.size());
        for (int k = 0; k < distances.size(); ++k) {
            instance.adjacency_matrix[i][k] = distances[k].second;
        }
    }
}

// For each node, compute score normalized by sum of distances to k nearest neighbors.
// Requires at least 6 nodes (self + 5 neighbors) in the adjacency matrix.
static void computeKNNS(ProblemInstance &instance) {
    if (instance.dimension < 6) {
        LOGB("computeKNNS: dimension=" << instance.dimension << " < 6, skipping KNN score computation");
        return;
    }

    for (int i = 0; i < instance.dimension; ++i) {
        DistanceType sum2 = instance.distance_matrix[i][instance.adjacency_matrix[i][1]]
                          + instance.distance_matrix[i][instance.adjacency_matrix[i][2]];

        instance.nodes[i].knn_2_dist_score = (sum2 > 0) ? instance.nodes[i].score / sum2 : 0;

        DistanceType sum5 = 0;
        for (int j = 1; j < 6; ++j) {
            sum5 += instance.distance_matrix[i][instance.adjacency_matrix[i][j]];
        }

        instance.nodes[i].knn_5_dist_score = (sum5 > 0) ? instance.nodes[i].score / sum5 : 0;
    }
}

// Euclidean distance in double precision, not rounded. Travel time equals distance.
static void computeEuclideanDistances(ProblemInstance &instance) {
    for (int i = 0; i < instance.dimension; ++i) {
        for (int k = 0; k < instance.dimension; ++k) {
            double dx = instance.nodes[i].x - instance.nodes[k].x;
            double dy = instance.nodes[i].y - instance.nodes[k].y;
            instance.distance_matrix[i][k] = std::sqrt(dx * dx + dy * dy);
        }
    }
}

static void print_first_n_matrix(const Matrix &matrix, const int n, const std::string &label, const int precision = 4) {
    int row_limit = std::min(n, static_cast<int>(matrix.getDimension()));
    // Set setw to handle both int and float (1 for decimal '.', 1 for '-', plus precision)
    int field_width = precision + 4 + 2; // add extra padding (4 for whole numbers, sign, +dot, +padding)
    std::cout << "First " << row_limit << "x" << row_limit << " block of distance matrix (" << label << "):" <<
            std::endl;

    // Save previous state
    std::streamsize prev_precision = std::cout.precision();
    std::ios::fmtflags prev_flags = std::cout.flags();

    std::cout << std::fixed << std::setprecision(precision);

    for (int i = 0; i < row_limit; ++i) {
        for (int j = 0; j < row_limit; ++j) {
            std::cout << std::setw(field_width) << matrix[i][j] << " ";
        }
        std::cout << std::endl;
    }

    std::cout.precision(prev_precision);
    std::cout.flags(prev_flags);
}


bool readProblemFileJson(const std::string &path, ProblemInstance &instance) {
    std::ifstream file(path);

    if (!file.is_open()) {
        LOGE("Could not open file " << path);
        return false;
    }

    nlohmann::json j;
    try {
        file >> j;
    } catch (const nlohmann::json::parse_error &e) {
        LOGE("Failed to parse JSON from " << path << ": " << e.what());
        return false;
    }

    // Basic validation of the input json
    bool has_matrix = j.contains("DistanceMatrix");
    bool has_coordinates = j.contains("Coordinates");

    std::string missing;
    for (const char *key: {"Requests", "Vehicles"}) {
        if (!j.contains(key)) {
            missing += std::string(missing.empty() ? "" : ", ") + key;
        }
    }
    if (!has_matrix && !has_coordinates) {
        missing += std::string(missing.empty() ? "" : ", ") + "DistanceMatrix or Coordinates";
    }
    if (!missing.empty()) {
        LOGE("Missing attributes in the input json " << path << ": " << missing);
        return false;
    }

    // Read the nodes, the explicit distance matrix defines their count when it is present
    instance.dimension = has_matrix ? j["DistanceMatrix"].size() : j["Coordinates"].size();
    instance.distance_matrix = Matrix(instance.dimension);
    instance.nodes.reserve(instance.dimension);

    for (int i = 0; i < instance.dimension; ++i) {
        Node node;
        node.id = i;
        node.demand = 0;

        if (has_coordinates) {
            node.x = j["Coordinates"][i][0].get<double>();
            node.y = j["Coordinates"][i][1].get<double>();
        }

        instance.nodes.push_back(node);
    }

    if (has_matrix) {
        const auto &distance_matrix_input = j["DistanceMatrix"];
        for (int i = 0; i < instance.dimension; ++i) {
            for (int k = 0; k < instance.dimension; ++k) {
                instance.distance_matrix[i][k] = distance_matrix_input[i][k].get<double>();
            }
        }
    } else {
        computeEuclideanDistances(instance);
    }

    instance.max_possible_score = 0;
    // Load requests
    auto requests = j["Requests"];
    for (const auto &req: requests) {
        int request_id = req.at("Id").get<int>();
        int pallet_space_expectation = req.at("PalletSpaceExpectation").get<int>();
        int score = req.at("Score").get<int>();

        Node &pickup_node = instance.nodes[req.at("Pickup").get<int>()];
        Node &delivery_node = instance.nodes[req.at("Delivery").get<int>()];

        pickup_node.request_id = request_id;
        pickup_node.demand = pallet_space_expectation;
        pickup_node.score = score; // Added for team orienteering pickup and delivery
        pickup_node.delivery_sibling = delivery_node.id;
        pickup_node.pickup_sibling = 0;
        instance.max_possible_score += score;

        delivery_node.request_id = request_id;
        delivery_node.demand = -pallet_space_expectation;
        delivery_node.score = 0; // Added for team orienteering pickup and delivery - score is on pickup
        delivery_node.pickup_sibling = pickup_node.id;
        delivery_node.delivery_sibling = 0;


        pickup_node.service_start = req.at("PickupTimeWindow").at("Min").get<int>();
        pickup_node.service_end = req.at("PickupTimeWindow").at("Max").get<int>();
        pickup_node.service_length = req.at("PickupServiceExpectation").get<int>();

        delivery_node.service_start = req.at("DeliveryTimeWindow").at("Min").get<int>();
        delivery_node.service_end = req.at("DeliveryTimeWindow").at("Max").get<int>();
        delivery_node.service_length = req.at("DeliveryServiceExpectation").get<int>();
    }

    LOGI("Max score in this instance is: " << instance.max_possible_score);

    // Handle the depots
    bool has_depot = false;
    for (int i = 0; i < instance.dimension; ++i) {
        if (instance.nodes[i].isDepot()) {
            if (has_depot) {
                LOGB("The input problem has more than 1 depot: [" << instance.nodes[i].id << "]");
            }
            instance.start_depot_index = i;
            instance.end_depot_index = i;
            instance.nodes[i].request_id = -1;
            instance.nodes[i].service_start = 0;
            instance.nodes[i].service_length = 0;
            instance.nodes[i].pickup_sibling = 0;
            instance.nodes[i].delivery_sibling = 0;
            has_depot = true;
        }
    }

    if (!has_depot) {
        LOGE("The input problem has no depot");
        return false;
    }

    instance.customer_count = instance.dimension - 1;

    // Prepare data for SISRs
    computeAdjacencyMatrix(instance);
    computeKNNS(instance);


    // Vehicle capacity
    auto vehicles = j["Vehicles"];
    instance.capacity = vehicles[0].at("CapacityVolume").get<int>();
    instance.vehicles = vehicles.size();
    instance.nodes[instance.start_depot_index].service_end = vehicles[0].at("MaxDuration");
    instance.nodes[instance.end_depot_index].service_end = vehicles[0].at("MaxDuration");

    const std::string label = "JSON";
#ifdef LOG_INFO
    print_nodes(instance.nodes, label);
    print_first_n_matrix(instance.distance_matrix, 5, label);
#endif
    return true;
}
