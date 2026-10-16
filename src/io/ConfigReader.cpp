#include "io/ConfigReader.hpp"

#include "util/Logging.hpp"

#include <iostream>
#include <fstream>

bool ConfigReader::load(const std::string &path) {
    std::ifstream file(path);

    if (!file.is_open()) {
        LOGE("Could not open config file " << path);
        return false;
    }

    try {
        file >> config;
    } catch (const nlohmann::json::parse_error &e) {
        LOGE("Failed to parse config file " << path << ": " << e.what());
        return false;
    }

    loaded = true;
    return true;
}
