#include "CompetitionSystem.h"
#include "Evaluation.h"
#include <boost/program_options.hpp>
#include <boost/filesystem.hpp>
#include <boost/tokenizer.hpp>
#include "nlohmann/json.hpp"
#include <signal.h>
#include <climits>
#include <cmath>
#include <memory>


#ifdef PYTHON
#if PYTHON
#include "pyMAPFPlanner.hpp"
#include <pybind11/embed.h>
#include "pyEntry.hpp"
#include "pyTaskScheduler.hpp"
#endif
#endif

namespace po = boost::program_options;
using json = nlohmann::json;

po::variables_map vm;
std::unique_ptr<BaseSystem> system_ptr;


void sigint_handler(int a)
{
    fprintf(stdout, "stop the simulation...\n");
    system_ptr->saveResults(vm["output"].as<std::string>(),vm["outputScreen"].as<int>(),vm["gzip"].as<bool>());
    _exit(0);
}


int main(int argc, char **argv)
{
#ifdef PYTHON
#if PYTHON
    pybind11::initialize_interpreter();
#endif
#endif
    // Declare the supported options.
    po::options_description desc("Allowed options");
    desc.add_options()("help", "produce help message")
        ("inputFile,i", po::value<std::string>()->required(), "input file name")
        ("output,o", po::value<std::string>()->default_value("./output.json"), "output results from the evaluation into a JSON formated file. If no file specified, the default name is 'output.json'")
        ("gzip", po::bool_switch()->default_value(false), "gzip-compress result JSON; append .gz to the output filename if needed")
        ("outputScreen,c", po::value<int>()->default_value(1), "the level of details in the output file, 1--showing all the output, 2--ignore the events and tasks, 3--ignore the events, tasks, errors, planner times, starts and paths")
        ("simulationTime,s", po::value<int>()->default_value(5000), "run simulation")
        ("fileStoragePath,f", po::value<std::string>()->default_value(""), "the large file storage path")
        ("planTimeLimit,t", po::value<int>()->default_value(1000), "planner budget per simulated step in milliseconds; multiplied by commitWindow per call")
        ("preprocessTimeLimit,p", po::value<int>()->default_value(300000), "the time limit for preprocessing in milliseconds")
        ("logFile,l", po::value<std::string>()->default_value(""), "redirect stdout messages into the specified log file")
        ("logDetailLevel,d", po::value<int>()->default_value(1), "the minimum severity level of log messages to display, 1--showing all the messages, 2--showing warnings and fatal errors, 3--showing fatal errors only")
        ("useTraffic,u", po::value<bool>()->default_value(false), "use of traffic in scheduling")
        ("pickupTraffic", po::value<bool>()->default_value(false)->implicit_value(false), "add pickup-flow traffic to sequential parking (models 4-7); false restores delivery-only parking traffic")
        ("assignNew,n", po::value<bool>()->default_value(false), "reserved for future use; currently has no effect")
        ("scheduleModel,m", po::value<int>()->default_value(1), "scheduler model, 1- flow, 2- flow with history edge cost, 3- greedy")
        ("parkingModel", po::value<int>()->default_value(1), "parking model: 1- random, 2- stay, 3- clearance preselection, 4- clearance parking flow, 5- all-cell clearance parking flow, 6- traffic parking flow, 7- task flow then combined clearance/traffic parking flow, 8- joint task/parking flow")
        ("parkingBeta", po::value<double>()->default_value(1), "parking strength coefficient: B = beta * (map width + height) / 3")
        ("b_c", po::value<double>()->default_value(2.0), "clearance penalty coefficient for parking models 5, 7, 8; model 6 keeps b_c=0")
        ("b_t", po::value<double>()->default_value(0.5), "traffic penalty coefficient for parking models 6, 7, 8; model 5 keeps b_t=0")
        ("boundaryAwareClearance", po::value<bool>()->default_value(true)->implicit_value(true), "treat outside-map cells as walls in base clearance; false restores boundary-ignoring clearance (smoothing is unchanged)")
        ("iterativeClearance", po::value<bool>()->default_value(false)->implicit_value(true), "select cells iteratively as virtual walls before smoothing (default: static map)")
        ("commitWindow,w", po::value<int>()->default_value(1), "number of action steps committed per planner call (positive)");
    clock_t start_time = clock();
    po::store(po::parse_command_line(argc, argv, desc), vm);

    if (vm.count("help"))
    {
        std::cout << desc << std::endl;
        return 1;
    }

    po::notify(vm);

    const double parking_beta = vm["parkingBeta"].as<double>();
    if (!std::isfinite(parking_beta) || parking_beta < 0.0)
    {
        std::cerr << "parkingBeta must be finite and non-negative.\n";
        return 1;
    }

    const int parking_model = vm["parkingModel"].as<int>();
    const double parking_b_c = vm["b_c"].as<double>();
    const double parking_b_t = vm["b_t"].as<double>();
    if (!std::isfinite(parking_b_c) || parking_b_c < 0.0 ||
        !std::isfinite(parking_b_t) || parking_b_t < 0.0)
    {
        std::cerr << "b_c and b_t must be finite and non-negative.\n";
        return 1;
    }
    if (parking_model < 1 || parking_model > 8)
    {
        std::cerr << "parkingModel must be between 1 and 8.\n";
        return 1;
    }

    const int commit_window = vm["commitWindow"].as<int>();
    const int step_time_limit = vm["planTimeLimit"].as<int>();
    if (commit_window <= 0 || step_time_limit <= 0 ||
        commit_window > INT_MAX / step_time_limit)
    {
        std::cerr << "commitWindow and planTimeLimit must be positive, and their product must fit in an int.\n";
        return 1;
    }

    boost::filesystem::path p(vm["inputFile"].as<std::string>());
    boost::filesystem::path dir = p.parent_path();
    std::string base_folder = dir.string();
    if (base_folder.size() > 0 && base_folder.back() != '/')
    {
        base_folder += "/";
    }

    int log_level = vm["logDetailLevel"].as<int>();
    if (log_level <= 1)
        log_level = 2; //info
    else if (log_level == 2)
        log_level = 3; //warning
    else
        log_level = 5; //fatal

    Logger *logger = new Logger(vm["logFile"].as<std::string>(),log_level);

    std::filesystem::path filepath(vm["output"].as<std::string>());
    if (filepath.parent_path().string().size() > 0 && !std::filesystem::is_directory(filepath.parent_path()))
    {
        logger->log_fatal("output directory does not exist",0);
        _exit(1);
    }


    Entry *planner = nullptr;

#ifdef PYTHON
#if PYTHON
        planner = new PyEntry();
#else
        planner = new Entry();
#endif
#endif

    auto input_json_file = vm["inputFile"].as<std::string>();
    json data;
    std::ifstream f(input_json_file);
    try
    {
        data = json::parse(f);
    }
    catch (json::parse_error error)
    {
        std::cerr << "Failed to load " << input_json_file << std::endl;
        std::cerr << "Message: " << error.what() << std::endl;
        exit(1);
    }

    auto map_path = read_param_json<std::string>(data, "mapFile");
    Grid grid(base_folder + map_path);

    planner->env->map_name = map_path.substr(map_path.find_last_of("/") + 1);
    planner->env->map_path = std::filesystem::absolute(base_folder + map_path).string();


    string file_storage_path = vm["fileStoragePath"].as<std::string>();
    if (file_storage_path==""){
      char const* tmp = getenv("LORR_LARGE_FILE_STORAGE_PATH");
      if ( tmp != nullptr ) {
        file_storage_path = string(tmp);
      }
    }

    // check if the path exists;
    if (file_storage_path!="" &&!std::filesystem::exists(file_storage_path)){
      std::ostringstream stringStream;
      stringStream << "fileStoragePath (" << file_storage_path << ") is not valid";
      logger->log_warning(stringStream.str());
    }
    planner->env->file_storage_path = file_storage_path;
    planner->env->parking_model = vm["parkingModel"].as<int>();
    planner->env->parking_beta = parking_beta;
    planner->env->parking_b_c = parking_b_c;
    planner->env->parking_b_t = parking_b_t;
    planner->env->boundary_aware_clearance = vm["boundaryAwareClearance"].as<bool>();
    planner->env->iterative_clearance = vm["iterativeClearance"].as<bool>();

    planner->scheduler->set_use_traffic(vm["useTraffic"].as<bool>());
    planner->scheduler->pickup_traffic = vm["pickupTraffic"].as<bool>();
    planner->scheduler->set_new_only(vm["assignNew"].as<bool>());
    planner->scheduler->set_solver(vm["scheduleModel"].as<int>());
    planner->commit_window = vm["commitWindow"].as<int>();

    ActionModel *model = new ActionModel(grid);
    model->set_logger(logger);

    int team_size = read_param_json<int>(data, "teamSize");

    std::vector<int> agents = read_int_vec(base_folder + read_param_json<std::string>(data, "agentFile"), team_size);
    std::vector<list<int>> tasks = read_int_vec(base_folder + read_param_json<std::string>(data, "taskFile"));
    if (agents.size() > tasks.size())
        logger->log_warning("Not enough tasks for robots (number of tasks < team size)");

    system_ptr = std::make_unique<BaseSystem>(grid, planner, agents, tasks, model);

    system_ptr->set_logger(logger);
    system_ptr->set_plan_time_limit(step_time_limit);
    system_ptr->set_preprocess_time_limit(vm["preprocessTimeLimit"].as<int>());

    system_ptr->set_num_tasks_reveal(read_param_json<float>(data, "numTasksReveal", 1));

    signal(SIGINT, sigint_handler);

    system_ptr->simulate(vm["simulationTime"].as<int>());


    system_ptr->saveResults(vm["output"].as<std::string>(),vm["outputScreen"].as<int>(),vm["gzip"].as<bool>());

    delete model;
    delete logger;
    _exit(0);
}
