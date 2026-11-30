#include <ament_index_cpp/get_package_prefix.hpp>
#include <nlohmann/json.hpp>
#include <rcl_yaml_param_parser/parser.h>
#include <rcutils/allocator.h>
#include <rcutils/error_handling.h>

#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

extern char** environ;

namespace {

using nlohmann::json;
using namespace std::chrono_literals;
namespace fs = std::filesystem;
using clock_type = std::chrono::steady_clock;

struct child_process {
  const char* name;
  std::vector<std::string> args;
  pid_t pid = 0;
};

using children = std::array<child_process, 3>;

void check_error(int error, const std::string& action) {
  if (error != 0) {
    throw std::system_error(error, std::generic_category(), action);
  }
}

std::string absolute_path(const char* path, const char* label) {
  if (*path == '\0') {
    throw std::invalid_argument(std::string(label) + " must not be empty");
  }
  return fs::absolute(path).string();
}

std::string readable_file(const char* path, const char* label) {
  const auto file = absolute_path(path, label);
  if (!fs::is_regular_file(file) || access(file.c_str(), R_OK) != 0) {
    throw std::invalid_argument(std::string(label) + " must be a readable file: " + file);
  }
  return file;
}

std::string standing_positions(const std::string& filename) {
  std::ifstream file(filename);
  if (!file) {
    throw std::runtime_error("Cannot open standing positions file: " + filename);
  }
  json data;
  try {
    data = json::parse(file);
  } catch (const json::parse_error& error) {
    throw std::invalid_argument("Invalid standing positions JSON in " + filename + ": " + error.what());
  }
  if (!data.is_array() || data.size() != 18 ||
    !std::all_of(data.begin(), data.end(), [](const json& value) {
      return value.is_number_integer() && value >= 0 && value <= 1000;
    }))
  {
    throw std::invalid_argument("Standing positions must contain 18 integers in [0, 1000], ordered by servo ID");
  }
  return data.dump();
}

std::string checked_params_file(const char* path) {
  const auto filename = readable_file(path, "ROS parameter file");
  using params_ptr = std::unique_ptr<rcl_params_t, decltype(&rcl_yaml_node_struct_fini)>;
  const params_ptr params(rcl_yaml_node_struct_init(rcutils_get_default_allocator()), rcl_yaml_node_struct_fini);
  if (!params) {
    throw std::runtime_error("Cannot initialize the ROS parameter parser");
  }
  if (!rcl_parse_yaml_file(filename.c_str(), params.get())) {
    const std::string reason = rcutils_get_error_string().str;
    rcutils_reset_error();
    throw std::invalid_argument("Invalid ROS parameter file " + filename + ": " + reason);
  }

  // ROS merges node selectors in file order. The launcher owns these four inputs for all nodes.
  constexpr std::array<std::string_view, 4> reserved{
    "hardware_config", "standing_positions", "serial_port", "mode"
  };
  for (std::size_t index = 0; index < params->num_nodes; ++index) {
    const auto& node = params->params[index];
    for (std::size_t parameter = 0; parameter < node.num_params; ++parameter) {
      const std::string_view name(node.parameter_names[parameter]);
      if (std::find(reserved.begin(), reserved.end(), name) != reserved.end()) {
        throw std::invalid_argument("Parameter " + std::string(name) + " is reserved by the V1 launcher");
      }
    }
  }
  return filename;
}

child_process make_child(const char* package, const char* name, const std::string& ns,
  const std::string& params_file)
{
  const auto executable = fs::path(ament_index_cpp::get_package_prefix(package)) / "lib" / package / name;
  if (!fs::is_regular_file(executable) || access(executable.c_str(), X_OK) != 0) {
    throw std::runtime_error("Node executable is unavailable: " + executable.string());
  }
  child_process child{name, {executable.string(), "--ros-args", "-r", "__ns:=" + ns}};
  if (!params_file.empty()) {
    child.args.insert(child.args.end(), {"--params-file", params_file});
  }
  return child;
}

children make_children(char* const argv[], int argc) {
  const auto config = readable_file(argv[1], "Hardware config");
  const auto standing = standing_positions(readable_file(argv[2], "Standing positions file"));
  const auto port = absolute_path(argv[3], "Serial port");
  const std::string ns = argc >= 5 ? argv[4] : "/";
  if (ns.empty() || ns.front() != '/') {
    throw std::invalid_argument("Namespace must begin with '/'");
  }
  const auto params_file = argc == 6 && std::string(argv[5]) != "-" ?
    checked_params_file(argv[5]) : std::string{};

  children nodes{
    make_child("hexapod_control", "hexapod_command", ns, params_file),
    make_child("hexapod_control", "hexapod_planner", ns, params_file),
    make_child("hexapod_hardware", "hexapod_serial", ns, params_file)
  };
  const auto hardware_parameter = "hardware_config:=" + json(config).dump();
  for (auto* child : {&nodes[1], &nodes[2]}) {
    child->args.insert(child->args.end(), {"-p", hardware_parameter, "-p", "standing_positions:=" + standing});
  }
  nodes[2].args.insert(nodes[2].args.end(), {"-p", "mode:=execute", "-p", "serial_port:=" + json(port).dump()});
  return nodes;
}

class spawn_attributes {
public:
  spawn_attributes(const sigset_t& signals, const sigset_t& child_mask) {
    check_error(posix_spawnattr_init(&value_), "Initialize process attributes");
    try {
      check_error(posix_spawnattr_setflags(&value_,
        POSIX_SPAWN_SETPGROUP | POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF), "Set process flags");
      check_error(posix_spawnattr_setpgroup(&value_, 0), "Set child process group");
      check_error(posix_spawnattr_setsigmask(&value_, &child_mask), "Set child signal mask");
      check_error(posix_spawnattr_setsigdefault(&value_, &signals), "Set child signal defaults");
    } catch (...) {
      posix_spawnattr_destroy(&value_);
      throw;
    }
  }

  ~spawn_attributes() { posix_spawnattr_destroy(&value_); }
  spawn_attributes(const spawn_attributes&) = delete;
  spawn_attributes& operator=(const spawn_attributes&) = delete;

  void start(child_process& child) const {
    std::vector<char*> argv;
    argv.reserve(child.args.size() + 1);
    for (auto& arg : child.args) {
      argv.push_back(arg.data());
    }
    argv.push_back(nullptr);
    pid_t pid = 0;
    const int error = posix_spawn(&pid, argv.front(), nullptr, &value_, argv.data(), environ);
    if (error != 0) {
      check_error(error, std::string("Start ") + child.name);
    }
    child.pid = pid;
  }

private:
  posix_spawnattr_t value_;
};

bool reap_until(children& nodes, const sigset_t& signals, clock_type::duration grace) {
  const auto deadline = clock_type::now() + grace;
  for (;;) {
    for (auto& child : nodes) {
      if (child.pid > 0 && waitpid(child.pid, nullptr, WNOHANG) == child.pid) {
        child.pid = 0;
      }
    }
    if (std::none_of(nodes.begin(), nodes.end(), [](const auto& child) { return child.pid > 0; })) {
      return true;
    }
    const auto left = deadline - clock_type::now();
    if (left <= clock_type::duration::zero()) {
      return false;
    }
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(left);
    const auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(left - seconds);
    const timespec timeout{static_cast<time_t>(seconds.count()), static_cast<long>(nanoseconds.count())};
    if (sigtimedwait(&signals, nullptr, &timeout) < 0 && errno != EAGAIN && errno != EINTR) {
      return false;
    }
  }
}

void signal_children(const children& nodes, int signal_number) {
  for (const auto& child : nodes) {
    if (child.pid > 0 && kill(-child.pid, signal_number) != 0 && errno != ESRCH) {
      const std::error_code error(errno, std::generic_category());
      std::cerr << "hexapod_launch: cannot signal " << child.name << ": " << error.message() << '\n';
    }
  }
}

bool stop_children(children& nodes, const sigset_t& signals, int first_signal) {
  signal_children(nodes, first_signal);
  if (reap_until(nodes, signals, 1750ms)) {
    return true;
  }
  if (first_signal != SIGTERM) {
    signal_children(nodes, SIGTERM);
    if (reap_until(nodes, signals, 750ms)) {
      return true;
    }
  }
  signal_children(nodes, SIGKILL);
  if (reap_until(nodes, signals, 750ms)) {
    return true;
  }
  std::cerr << "hexapod_launch: timed out waiting for child processes to exit\n";
  return false;
}

int wait_for_shutdown(const children& nodes, const sigset_t& signals) {
  for (;;) {
    const int received = sigwaitinfo(&signals, nullptr);
    if (received == SIGINT || received == SIGTERM) {
      return received;
    }
    if (received == SIGCHLD) {
      siginfo_t status{};
      if (waitid(P_ALL, 0, &status, WEXITED | WNOHANG | WNOWAIT) != 0) {
        check_error(errno, "Check node exit");
      }
      if (status.si_pid != 0) {
        const auto child = std::find_if(nodes.begin(), nodes.end(), [&status](const auto& node) {
          return node.pid == status.si_pid;
        });
        const auto* name = child == nodes.end() ? "child process" : child->name;
        std::cerr << "hexapod_launch: " << name
                  << (status.si_code == CLD_EXITED ? " exited with status " : " terminated by signal ")
                  << status.si_status << '\n';
        return SIGCHLD;
      }
    } else if (received < 0 && errno != EINTR) {
      check_error(errno, "Wait for shutdown signal");
    }
  }
}

int supervise(children& nodes) {
  const std::array<int, 3> watched{SIGINT, SIGTERM, SIGCHLD};
  sigset_t signals;
  sigemptyset(&signals);
  for (const auto signal_number : watched) {
    sigaddset(&signals, signal_number);
  }
  sigset_t child_mask;
  if (sigprocmask(SIG_BLOCK, &signals, &child_mask) != 0) {
    check_error(errno, "Block supervisor signals");
  }
  for (const auto signal_number : watched) {
    sigdelset(&child_mask, signal_number);
    struct sigaction action{};
    action.sa_handler = SIG_DFL;
    sigemptyset(&action.sa_mask);
    if (sigaction(signal_number, &action, nullptr) != 0) {
      check_error(errno, "Set default signal action");
    }
  }
  const spawn_attributes attributes(signals, child_mask);
  int shutdown_signal = SIGCHLD;
  try {
    for (auto& child : nodes) {
      attributes.start(child);
    }
    shutdown_signal = wait_for_shutdown(nodes, signals);
  } catch (...) {
    stop_children(nodes, signals, SIGINT);
    throw;
  }
  const bool stopped = stop_children(nodes, signals, shutdown_signal == SIGTERM ? SIGTERM : SIGINT);
  return stopped && shutdown_signal != SIGCHLD ? 0 : 1;
}

}  // namespace

int main(int argc, char* argv[]) {
  if (argc < 4 || argc > 6) {
    std::cerr << "Usage: hexapod_launch HARDWARE_JSON STANDING_JSON SERIAL_PORT [NAMESPACE [ROS_PARAMS_YAML]]\n";
    return 2;
  }
  try {
    auto nodes = make_children(argv, argc);
    return supervise(nodes);
  } catch (const std::exception& error) {
    std::cerr << "hexapod_launch: " << error.what() << '\n';
    return 1;
  }
}
