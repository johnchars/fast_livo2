#include "LIVMapper.h"

#include <rcl/arguments.h>
#include <rclcpp/parameter_map.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <deque>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>

namespace {
using Parameters = std::map<std::string, rclcpp::ParameterValue>;
using ModeService = std_srvs::srv::SetBool;

const std::set<std::string> control_parameters = {
    "managed_mode", "mode", "lio_params_file", "livo_params_file", "camera_params_file", "use_sim_time"};

bool persistentParameter(const std::string& name) {
  // rclcpp owns read-only /clock QoS declarations for the persistent node.
  return control_parameters.count(name) || name.rfind("qos_overrides.", 0) == 0;
}

std::unique_ptr<LIVMapper> createMapper(rclcpp::Node::SharedPtr node, bool initialize_output = true) {
  auto mapper = std::make_unique<LIVMapper>(node, node->get_name(), node->get_node_options(), initialize_output);
  image_transport::ImageTransport transport(node);
  mapper->initializeSubscribersAndPublishers(node, transport);
  return mapper;
}

// Parse with ROS's native YAML selector/type/precedence rules, without creating
// a probe node. The actual node name (including namespace/remaps) selects YAML.
Parameters loadParameters(const std::string& profile, const std::string& camera, const char* node_name) {
  rclcpp::NodeOptions options;
  options.use_global_arguments(false);
  options.arguments({"--ros-args", "--params-file", profile, "--params-file", camera});
  rcl_params_t* raw_parameters = nullptr;
  const auto result = rcl_arguments_get_param_overrides(&options.get_rcl_node_options()->arguments, &raw_parameters);
  std::unique_ptr<rcl_params_t, decltype(&rcl_yaml_node_struct_fini)> parsed(raw_parameters, rcl_yaml_node_struct_fini);
  if (result != RCL_RET_OK)
    rclcpp::exceptions::throw_from_rcl_error(result);
  if (!parsed)
    throw std::runtime_error("No parameters found in configuration files");
  Parameters parameters;
  const auto matched = rclcpp::parameter_map_from(parsed.get(), node_name);
  for (const auto& entry : matched) {
    for (const auto& parameter : entry.second) {
      if (!persistentParameter(parameter.get_name())) {
        parameters[parameter.get_name()] = parameter.get_parameter_value();
      }
    }
  }
  return parameters;
}

// A plain C++ owner, not another ROS node. The node and its service survive
// every mapper replacement; algorithm subscriptions/timers belong to LIVMapper.
class MapperManager {
 public:
  explicit MapperManager(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {}

  void start() {
    const auto mode = node_->get_parameter("mode").as_string();
    if (mode != "lio" && mode != "livo")
      throw std::runtime_error("mode must be lio or livo");
    apply(mode == "livo");
    service_ = node_->create_service<ModeService>(
        "set_livo_mode", [this](std::shared_ptr<rmw_request_id_t> header, ModeService::Request::SharedPtr request) {
          // Defer replacement until spin_some has returned. Destroying a mapper
          // inside a shared-node callback could invalidate callbacks ready in
          // the executor, or destroy the mapper during its own processOnce().
          requests_.push_back({std::move(header), request->data});
        });
  }

  void processOnce() {
    while (!requests_.empty() && rclcpp::ok()) {
      const auto request = requests_.front();
      requests_.pop_front();
      ModeService::Response response;
      RCLCPP_INFO(node_->get_logger(), "Change mode to [%s].", request.livo ? "LIVO" : "LIO");
      try {
        const bool changed = apply(request.livo);
        response.success = true;
        response.message = changed ? "Configuration applied; mapper reset. Awaiting IMU initialization." :
                                     "Configuration unchanged; mapper state preserved.";
      } catch (const std::exception& error) {
        response.success = false;
        response.message = std::string("Configuration rejected; previous mapper retained: ") + error.what();
        RCLCPP_ERROR(node_->get_logger(), "%s", response.message.c_str());
      }
      service_->send_response(*request.header, response);
    }
    mapper_->processOnce(false);
  }

  void save() {
    if (mapper_)
      mapper_->savePCD();
  }

 private:
  Parameters currentParameters() const {
    Parameters result;
    for (const auto& name : node_->list_parameters({}, 0).names) {
      // Plugin/infrastructure declarations with a static type belong to the
      // persistent node. Profile keys and mapper defaults are reloadable.
      if (!persistentParameter(name) && node_->describe_parameter(name).dynamic_typing) {
        result.emplace(name, node_->get_parameter(name).get_parameter_value());
      }
    }
    return result;
  }

  void replaceParameters(const Parameters& parameters) {
    // Remove defaults and keys from the previous profile too. Otherwise a key
    // omitted by the new YAML would silently retain the previous mode's value.
    for (const auto& parameter : currentParameters())
      node_->undeclare_parameter(parameter.first);
    for (const auto& parameter : parameters) {
      if (persistentParameter(parameter.first))
        continue;
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.dynamic_typing = true;
      node_->declare_parameter(parameter.first, parameter.second, descriptor, true);
    }
  }

  bool apply(bool livo) {
    const auto profile = node_->get_parameter(livo ? "livo_params_file" : "lio_params_file").as_string();
    const auto camera = node_->get_parameter("camera_params_file").as_string();
    if (profile.empty() || camera.empty())
      throw std::runtime_error("Profile and camera YAML paths are required");
    auto parameters = loadParameters(profile, camera, node_->get_fully_qualified_name());
    const auto image_enabled = parameters.find("common.img_en");
    if (image_enabled == parameters.end() || image_enabled->second.get<int64_t>() != (livo ? 1 : 0)) {
      throw std::runtime_error("common.img_en must match the requested mode (LIO=0, LIVO=1)");
    }
    // The simulation clock remains owned by the persistent node.
    parameters.emplace("use_sim_time", node_->get_parameter("use_sim_time").get_parameter_value());
    if (mapper_ && parameters == active_parameters_)
      return false;
    const auto previous_parameters = currentParameters();
    try {
      replaceParameters(parameters);
      // No executor callbacks run here. Both objects temporarily share the
      // persistent node, and the old estimator survives a construction failure.
      auto replacement = createMapper(node_, false);
      if (mapper_)
        mapper_->savePCD();
      replacement->initializeFiles();
      mapper_.swap(replacement);
    } catch (...) {
      replaceParameters(previous_parameters);
      throw;
    }
    active_parameters_ = std::move(parameters);
    RCLCPP_INFO(node_->get_logger(), "%s configuration active; estimator and local map reset", livo ? "LIVO" : "LIO");
    return true;
  }

  struct Request {
    std::shared_ptr<rmw_request_id_t> header;
    bool livo;
  };
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<LIVMapper> mapper_;
  Parameters active_parameters_;
  std::deque<Request> requests_;
  rclcpp::Service<ModeService>::SharedPtr service_;
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<rclcpp::Node>("fast_livo2", options);
    if (!node->has_parameter("managed_mode"))
      node->declare_parameter<bool>("managed_mode", false);
    if (!node->get_parameter("managed_mode").as_bool()) {
      // Other sensor launches still pass algorithm YAML directly to this node.
      auto mapper = createMapper(node);
      mapper->run(node);
    } else {
      if (!node->has_parameter("mode"))
        node->declare_parameter<std::string>("mode", "lio");
      for (const auto* name : {"lio_params_file", "livo_params_file", "camera_params_file"}) {
        if (!node->has_parameter(name))
          node->declare_parameter<std::string>(name, "");
      }
      MapperManager manager(node);
      manager.start();
      rclcpp::WallRate rate(1000);
      while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        if (!rclcpp::ok())
          break;
        manager.processOnce();
        rate.sleep();
      }
      manager.save();
    }
  } catch (const std::exception& error) {
    if (rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("fast_livo2"), "%s", error.what());
      result = 1;
    }
  }
  rclcpp::shutdown();
  return result;
}
