#pragma once

#include <string>

class ProblemInstance;

bool readProblemFileJson(const std::string &path, ProblemInstance &instance);
