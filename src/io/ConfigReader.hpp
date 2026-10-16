#pragma once

#include <string>

#include "lib/json.hpp"

struct ConfigReader {
    nlohmann::json config;
    bool loaded = false;

    bool load(const std::string &path);

    template<typename T>
    T get(const std::string &key, const T &default_value) const {
        if (!loaded) return default_value;
        return config.value(key, default_value);
    }

    bool contains(const std::string &key) const {
        if (!loaded) return false;
        return config.contains(key);
    }

    nlohmann::json getArray(const std::string &key) const {
        if (!loaded) return nlohmann::json::array();
        if (!config.contains(key)) return nlohmann::json::array();
        return config[key];
    }
};
