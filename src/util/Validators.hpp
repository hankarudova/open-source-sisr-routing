#pragma once

class ProblemInstance;
class Route;
class Solution;

constexpr double DISTANCE_COMPARISON_TOLERANCE = 1e-6;

void validateRouteScore(const ProblemInstance& problem, const Route& route, const char* caller);
void validateTotalScore(const ProblemInstance& problem, const Solution& solution, const char* caller);

void validateRouteCost(const ProblemInstance& problem, const Route& route, const char* caller);
void validateTotalCost(const ProblemInstance& problem, const Solution& solution, const char* caller);

void validateRouteFeasibility(const ProblemInstance& problem, const Route& route, const char* caller);
void validateSolutionFeasibility(const ProblemInstance& problem, const Solution& solution, const char* caller);
void validateSolutionConsistency(const ProblemInstance& problem, const Solution& solution, const char* caller);
void validateRouteVariables(const ProblemInstance& problem, const Route& route, const char* caller);

#ifdef VALIDATION_ENABLED
#define VALIDATE_ROUTE_SCORE(problem, route, __func__) validateRouteScore(problem, route, __func__)
#define VALIDATE_TOTAL_SCORE(problem, solution, __func__) validateTotalScore(problem, solution, __func__)
#define VALIDATE_ROUTE_COST(problem, route, __func__) validateRouteCost(problem, route, __func__)
#define VALIDATE_TOTAL_COST(problem, solution, __func__) validateTotalCost(problem, solution, __func__)
#define VALIDATE_ROUTE_FEASIBILITY(problem, route, __func__) validateRouteFeasibility(problem, route, __func__)
#define VALIDATE_SOLUTION_FEASIBILITY(problem, solution, __func__) validateSolutionFeasibility(problem, solution, __func__)
#define VALIDATE_SOLUTION_CONSISTENCY(problem, solution, __func__) validateSolutionConsistency(problem, solution, __func__)
#define VALIDATE_ROUTE_VARIABLES(problem, route, __func__) validateRouteVariables(problem, route, __func__)
#else
#define VALIDATE_ROUTE_SCORE(problem, route, __func__)
#define VALIDATE_TOTAL_SCORE(problem, solution, __func__)
#define VALIDATE_ROUTE_COST(problem, route, __func__)
#define VALIDATE_TOTAL_COST(problem, solution, __func__)
#define VALIDATE_ROUTE_FEASIBILITY(problem, route, __func__)
#define VALIDATE_SOLUTION_FEASIBILITY(problem, solution, __func__)
#define VALIDATE_SOLUTION_CONSISTENCY(problem, solution, __func__)
#define VALIDATE_ROUTE_VARIABLES(problem, route, __func__)
#endif
