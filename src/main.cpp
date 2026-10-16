#include "model/ProblemInstance.hpp"
#include "model/Solution.hpp"
#include "solver/Sisrs.hpp"
#include "io/ProblemReader.hpp"
#include "util/Logging.hpp"

#include <chrono>

#include "../lib/cxxopts.hpp"

int main(int argc, char *argv[])
{

    cxxopts::Options options("solver", "Open-source C++ implementation of Slack Induction by String Removals for capacitated team orienteering pickup and delivery problem with time windows");
    options.add_options()
        ("instance", "Path to the instance file", cxxopts::value<std::string>())
        ("configuration", "Path to the JSON configuration file", cxxopts::value<std::string>())
        ("output-json", "Path to the output file to save the JSON-style result", cxxopts::value<std::string>())
        ("output-agg", "Path to the output file to save (append) the aggregated run result", cxxopts::value<std::string>())
        ("v,verbose", "Enable detailed logging output", cxxopts::value<bool>()->default_value("false"))
        ("h,help", "Print usage")
    ;
    cxxopts::ParseResult cli_args;
    try {
        cli_args = options.parse(argc, argv);
    } catch (const cxxopts::exceptions::exception &e) {
        LOGE(e.what() << "\n" << options.help());
        return 1;
    }

    if (cli_args.count("help")) {
        std::cout << options.help() << std::endl;
        return 0;
    }
    if (cli_args.count("instance") == 0) {
        LOGE("The required argument --instance must be provided.\n" << options.help());
        return 1;
    }
    if (cli_args.count("configuration") == 0) {
        LOGE("The required argument --configuration must be provided.\n" << options.help());
        return 1;
    }

    std::string input_path = cli_args["instance"].as<std::string>();
    std::string config_path = cli_args["configuration"].as<std::string>();

    std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();

    std::string base_filename = input_path.substr(input_path.find_last_of("/\\") + 1);
    auto dot_pos = base_filename.find_last_of('.');
    if (dot_pos == std::string::npos) {
        LOGE("Input file has no extension.");
        return 1;
    }
    std::string file_extension = base_filename.substr(dot_pos + 1);

    ProblemInstance problem;
    std::string filename_without_extension = base_filename.substr(0, dot_pos);
    problem.name = filename_without_extension;

    if (file_extension == "json")
    {
        if (!readProblemFileJson(input_path, problem))
        {
            LOGE("Problem loading the input file.");
            return 1;
        }
    }
    else
    {
        LOGE("Unknown input file format.");
        return 1;
    }

    // Initialize the solver class
    Sisrs solver(problem, config_path, cli_args["verbose"].as<bool>());
    if (!solver.configLoaded()) {
        LOGE("Problem loading the configuration file.");
        return 1;
    }

    // Solve the problem
    solver.localSearch();

    std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
    float duration = std::chrono::duration<float>(end - begin).count();

    // Write json output
    if (cli_args.count("output-json") != 0)
    {
        std::string json_out_path = cli_args["output-json"].as<std::string>();

        if (!solver.saveJson(json_out_path, duration))
        {
            LOGE("Error storing output.");
            return 1;
        }
    }

    // Write into aggregated experiment document
    if (cli_args.count("output-agg") != 0)
    {
        std::string aggregated_out_path = cli_args["output-agg"].as<std::string>();

        std::ofstream outFile(aggregated_out_path, std::ios::app);
        if (outFile.is_open())
        {
            outFile << filename_without_extension << " " << solver.sol_best->total_score << " " << solver.sol_best->total_cost << " " << solver.sol_best->routes_count << " " << duration << std::endl;
            outFile.close();
            std::cout << "Aggregated file written successfully!" << std::endl;
        }
        else
        {
            LOGE("Failed to open the aggregated file " << aggregated_out_path);
            return 1;
        }
    }
    #ifdef LOG_INFO
        solver.sol_best->print(std::cout);
    #endif
    std::cout << "Best solution score (sum of all request scores), distance & no. vehicles: " << solver.sol_best->total_score
              << " (" << solver.sol_best->problem.max_possible_score << ") " << solver.sol_best->total_cost << " "
              << solver.sol_best->routes_count << " Computation time (s): " << duration << std::endl;
    return 0;
}