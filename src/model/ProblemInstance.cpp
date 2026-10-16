#include "model/ProblemInstance.hpp"

ProblemInstance::ProblemInstance()
    : dimension(0),
      vehicles(0),
      customer_count(0),
      start_depot_index(0),
      end_depot_index(0),
      capacity(0),
      max_possible_score(0) {
}

Matrix::Matrix() : dimension(0) {
}

Matrix::Matrix(size_t dim)
    : dimension(dim), data(dim * dim, DistanceType()) {
}

void print_nodes(const std::vector<Node> &nodes, const std::string &label) {
    std::cout << "--- " << label << " Nodes ---" << std::endl;
    std::cout << "Idx  Id       X       Y  Demand  S_Start  S_End  S_Len  P_Sib  D_Sib  ReqID" << std::endl;
    for (size_t i = 0; i < nodes.size(); ++i) {
        const Node &n = nodes[i];
        std::cout << std::setw(3) << i << " "
                << std::setw(3) << n.id << " "
                << std::setw(7) << n.x << " "
                << std::setw(7) << n.y << " "
                << std::setw(6) << n.demand << " "
                << std::setw(8) << n.service_start << " "
                << std::setw(6) << n.service_end << " "
                << std::setw(6) << n.service_length << " "
                << std::setw(5) << n.pickup_sibling << " "
                << std::setw(5) << n.delivery_sibling << " "
                << std::setw(6) << n.request_id
                << std::endl;
    }
}

void ProblemInstance::print() const {
    std::cout << "ProblemInstance:" << std::endl;
    std::cout << "Name: " << name << std::endl;
    std::cout << "Dimension: " << dimension << std::endl;
    std::cout << "Vehicles: " << vehicles << std::endl;
    std::cout << "Customer Count: " << customer_count << std::endl;
    std::cout << "Capacity: " << capacity << std::endl;
    std::cout << "Start Depot Index: " << start_depot_index << std::endl;
    std::cout << "End Depot Index: " << end_depot_index << std::endl;
    std::cout << "Max Possible Score: " << max_possible_score << std::endl;

    print_nodes(nodes, name);
}
