// Copyright 2026 The Autoware Foundation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Minimal Python bindings for planning scenario tests.
//
// Exposes only what a scenario test needs to drive Autoware composable nodes
// from Python, in the test's own process, on the test's own thread:
//
// - Context:        rclcpp's default context (not rclpy's)
// - Executor:       rclcpp::executors::SingleThreadedExecutor, spun only on call
// - ComponentLoader: rclcpp_components::ComponentManager's public loading API
//                    (get_component_resources + create_component_factory)
// - IoNode:         an rclcpp::Node whose publishers / subscriptions carry
//                    CDR-serialized messages (rclcpp::GenericPublisher /
//                    GenericSubscription), so no per-type binding is needed:
//                    Python serializes with rclpy.serialization.
//
// Nothing here spins in the background, and nothing replaces an rclcpp class.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp_components/component_manager.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <rclcpp_components/node_instance_wrapper.hpp>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <chrono>
#include <cstring>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace py = pybind11;

namespace autoware::testing::planning
{

namespace
{
std::chrono::nanoseconds to_ns(const double seconds)
{
  return std::chrono::nanoseconds(static_cast<int64_t>(seconds * 1e9));
}

rclcpp::QoS make_qos(const size_t depth, const bool reliable, const bool transient_local)
{
  rclcpp::QoS qos{rclcpp::KeepLast(depth)};
  reliable ? qos.reliable() : qos.best_effort();
  transient_local ? qos.transient_local() : qos.durability_volatile();
  return qos;
}
}  // namespace

class Context
{
public:
  // The process's default context, not one of its own: components reach for it on their own
  // (tf2_ros::TransformListener's spin thread builds an executor on it, for one), so it must be
  // the one they are loaded into. One test session at a time per process; it may be
  // initialized again once shut down.
  Context(const std::vector<std::string> & args, const std::optional<size_t> domain_id)
  : context_(rclcpp::contexts::get_global_default_context())
  {
    if (context_->is_valid()) {
      throw std::runtime_error("the default rclcpp context is already initialized");
    }
    std::vector<const char *> argv;
    argv.reserve(args.size());
    for (const auto & arg : args) {
      argv.push_back(arg.c_str());
    }
    rclcpp::InitOptions options;
    options.auto_initialize_logging(true);
    if (domain_id) {
      options.set_domain_id(*domain_id);
    }
    context_->init(static_cast<int>(argv.size()), argv.data(), options);
  }

  ~Context() { shutdown(); }

  void shutdown()
  {
    if (context_ && context_->is_valid()) {
      context_->shutdown("autoware_testing: planning scenario test finished");
    }
  }

  bool ok() const { return context_ && context_->is_valid(); }
  std::shared_ptr<rclcpp::Context> get() const { return context_; }

private:
  std::shared_ptr<rclcpp::Context> context_;
};

class Executor
{
public:
  explicit Executor(const Context & context)
  {
    rclcpp::ExecutorOptions options;
    options.context = context.get();
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(options);
  }

  void add_node(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
  {
    executor_->add_node(node, true);
  }

  void remove_node(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
  {
    executor_->remove_node(node, true);
  }

  /// rclcpp::Executor::spin_some: the work ready now, once.
  void spin_some(const double max_duration_s)
  {
    py::gil_scoped_release release;
    executor_->spin_some(to_ns(max_duration_s));
  }

  /// rclcpp::Executor::spin_all: the work ready now and whatever it makes ready, until none is
  /// left or max_duration_s has passed (a running callback is never interrupted).
  void spin_all(const double max_duration_s)
  {
    py::gil_scoped_release release;
    executor_->spin_all(to_ns(max_duration_s));
  }

  std::shared_ptr<rclcpp::Executor> get() const { return executor_; }

private:
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

/// A composable node loaded through rclcpp_components.
struct LoadedComponent
{
  std::string fully_qualified_name;
  rclcpp_components::NodeInstanceWrapper wrapper;
  std::shared_ptr<Executor> executor;
};

class ComponentLoader
{
public:
  explicit ComponentLoader(const Context & context, const std::string & name)
  {
    // The manager's own services are created but never spun: components are loaded through its
    // public API, which keeps the class loaders alive for as long as the manager lives.
    manager_ = std::make_shared<rclcpp_components::ComponentManager>(
      std::weak_ptr<rclcpp::Executor>(), name,
      rclcpp::NodeOptions()
        .context(context.get())
        .start_parameter_services(false)
        .start_parameter_event_publisher(false)
        .use_global_arguments(false));
  }

  ~ComponentLoader() { unload_all(); }

  /// Load `plugin` from `package` and add it to `executor`.
  ///
  /// `arguments` are ROS command line arguments as a launch file would pass them
  /// (`-r from:=to`, `--params-file f`, `-p name:=value`); `--ros-args` is prepended.
  std::string load(
    const std::shared_ptr<Executor> & executor, const std::string & package,
    const std::string & plugin, const std::string & node_name, const std::string & node_namespace,
    const std::vector<std::string> & arguments, const bool use_intra_process_comms)
  {
    const auto resources = manager_->get_component_resources(package);
    for (const auto & resource : resources) {
      if (resource.first != plugin) {
        continue;
      }
      const auto factory = manager_->create_component_factory(resource);
      if (!factory) {
        throw std::runtime_error("cannot create a factory for " + plugin);
      }
      std::vector<std::string> args{"--ros-args", "-r", "__node:=" + node_name};
      if (!node_namespace.empty()) {
        args.insert(args.end(), {"-r", "__ns:=" + node_namespace});
      }
      args.insert(args.end(), arguments.begin(), arguments.end());

      const auto options = rclcpp::NodeOptions()
                             .context(manager_->get_node_base_interface()->get_context())
                             .use_global_arguments(false)
                             .use_intra_process_comms(use_intra_process_comms)
                             // The /clock subscription runs in the node's default callback group,
                             // on the executor the test spins, instead of a thread of its own.
                             .use_clock_thread(false)
                             .arguments(args);

      LoadedComponent component{"", factory->create_node_instance(options), executor};
      const auto node = component.wrapper.get_node_base_interface();
      component.fully_qualified_name = node->get_fully_qualified_name();
      executor->add_node(node);
      components_.push_back(std::move(component));
      return components_.back().fully_qualified_name;
    }
    std::string known;
    for (const auto & resource : resources) {
      known += " " + resource.first;
    }
    throw std::runtime_error(
      "no component " + plugin + " in package " + package + " (it registers:" + known + ")");
  }

  void unload_all()
  {
    // Last loaded first, as a container tears down.
    while (!components_.empty()) {
      auto & component = components_.back();
      component.executor->remove_node(component.wrapper.get_node_base_interface());
      components_.pop_back();
    }
  }

  std::vector<std::string> loaded() const
  {
    std::vector<std::string> names;
    for (const auto & component : components_) {
      names.push_back(component.fully_qualified_name);
    }
    return names;
  }

private:
  std::shared_ptr<rclcpp_components::ComponentManager> manager_;
  std::vector<LoadedComponent> components_;
};

/// The test's side of the planner's topics: CDR in, CDR out.
class IoNode
{
public:
  IoNode(const Context & context, const std::string & name, const bool use_intra_process_comms)
  {
    node_ = std::make_shared<rclcpp::Node>(
      name, rclcpp::NodeOptions()
              .context(context.get())
              .use_global_arguments(false)
              .start_parameter_services(false)
              .start_parameter_event_publisher(false)
              .use_intra_process_comms(use_intra_process_comms)
              .use_clock_thread(false));
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base() const
  {
    return node_->get_node_base_interface();
  }

  void add_publisher(
    const std::string & topic, const std::string & type, const size_t depth, const bool reliable,
    const bool transient_local)
  {
    publishers_[topic] =
      node_->create_generic_publisher(topic, type, make_qos(depth, reliable, transient_local));
  }

  void publish(const std::string & topic, const py::bytes & data)
  {
    const auto view = std::string_view(data);
    rclcpp::SerializedMessage message(view.size());
    auto & raw = message.get_rcl_serialized_message();
    std::memcpy(raw.buffer, view.data(), view.size());
    raw.buffer_length = view.size();
    publisher(topic)->publish(message);
  }

  /// PublisherBase::wait_for_all_acked: every matched reliable reader has the samples.
  bool wait_for_all_acked(const std::string & topic, const double timeout_s)
  {
    py::gil_scoped_release release;
    return publisher(topic)->wait_for_all_acked(to_ns(timeout_s));
  }

  size_t subscription_count(const std::string & topic)
  {
    return publisher(topic)->get_subscription_count();
  }

  void add_subscription(
    const std::string & topic, const std::string & type, const size_t depth, const bool reliable,
    const bool transient_local)
  {
    auto & slot = received_[topic];
    subscriptions_[topic] = node_->create_generic_subscription(
      topic, type, make_qos(depth, reliable, transient_local),
      [&slot](std::shared_ptr<const rclcpp::SerializedMessage> message) {
        const auto & raw = message->get_rcl_serialized_message();
        slot.emplace_back(reinterpret_cast<const char *>(raw.buffer), raw.buffer_length);
      });
  }

  size_t publisher_count(const std::string & topic)
  {
    const auto it = subscriptions_.find(topic);
    if (it == subscriptions_.end()) {
      throw std::runtime_error("no subscription on " + topic);
    }
    return it->second->get_publisher_count();
  }

  /// The messages received on `topic` since the last take, oldest first.
  std::vector<py::bytes> take(const std::string & topic)
  {
    auto & slot = received_.at(topic);
    std::vector<py::bytes> out;
    out.reserve(slot.size());
    for (const auto & message : slot) {
      out.emplace_back(message);
    }
    slot.clear();
    return out;
  }

  /// Every topic of the graph with its types, as `ros2 topic list -t` lists it.
  std::map<std::string, std::vector<std::string>> topic_names_and_types() const
  {
    return node_->get_topic_names_and_types();
  }

  /// What one node publishes and subscribes to, from the ROS graph: {topic: [types]} each.
  std::pair<
    std::map<std::string, std::vector<std::string>>,
    std::map<std::string, std::vector<std::string>>>
  node_endpoints(const std::string & node_name, const std::string & node_namespace) const
  {
    const std::string ns = node_namespace.empty() ? "/" : node_namespace;
    return {
      node_->get_node_graph_interface()->get_publisher_names_and_types_by_node(node_name, ns),
      node_->get_node_graph_interface()->get_subscriber_names_and_types_by_node(node_name, ns)};
  }

private:
  std::shared_ptr<rclcpp::GenericPublisher> publisher(const std::string & topic)
  {
    const auto it = publishers_.find(topic);
    if (it == publishers_.end()) {
      throw std::runtime_error("no publisher on " + topic);
    }
    return it->second;
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::map<std::string, std::shared_ptr<rclcpp::GenericPublisher>> publishers_;
  std::map<std::string, std::shared_ptr<rclcpp::GenericSubscription>> subscriptions_;
  std::map<std::string, std::vector<std::string>> received_;
};

}  // namespace autoware::testing::planning

PYBIND11_MODULE(_planning_native, m)
{
  using autoware::testing::planning::ComponentLoader;
  using autoware::testing::planning::Context;
  using autoware::testing::planning::Executor;
  using autoware::testing::planning::IoNode;

  m.doc() = "rclcpp executors and composable nodes, driven from a planning scenario test";

  // NodeBaseInterface is passed between the classes below, never used from Python.
  py::class_<
    rclcpp::node_interfaces::NodeBaseInterface,
    std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface>>(m, "NodeBase");

  py::class_<Context, std::shared_ptr<Context>>(m, "Context")
    .def(
      py::init<const std::vector<std::string> &, std::optional<size_t>>(), py::arg("args"),
      py::arg("domain_id") = py::none())
    .def("shutdown", &Context::shutdown)
    .def("ok", &Context::ok);

  py::class_<Executor, std::shared_ptr<Executor>>(m, "SingleThreadedExecutor")
    .def(py::init<const Context &>(), py::arg("context"))
    .def("add_node", &Executor::add_node)
    .def("remove_node", &Executor::remove_node)
    .def("spin_some", &Executor::spin_some, py::arg("max_duration_s"))
    .def("spin_all", &Executor::spin_all, py::arg("max_duration_s"));

  py::class_<ComponentLoader, std::shared_ptr<ComponentLoader>>(m, "ComponentLoader")
    .def(py::init<const Context &, const std::string &>(), py::arg("context"), py::arg("name"))
    .def(
      "load", &ComponentLoader::load, py::arg("executor"), py::arg("package"), py::arg("plugin"),
      py::arg("node_name"), py::arg("node_namespace"), py::arg("arguments"),
      py::arg("use_intra_process_comms"))
    .def("unload_all", &ComponentLoader::unload_all)
    .def("loaded", &ComponentLoader::loaded);

  py::class_<IoNode, std::shared_ptr<IoNode>>(m, "IoNode")
    .def(
      py::init<const Context &, const std::string &, bool>(), py::arg("context"), py::arg("name"),
      py::arg("use_intra_process_comms"))
    .def("node_base", &IoNode::node_base)
    .def(
      "add_publisher", &IoNode::add_publisher, py::arg("topic"), py::arg("type"), py::arg("depth"),
      py::arg("reliable"), py::arg("transient_local"))
    .def("publish", &IoNode::publish, py::arg("topic"), py::arg("data"))
    .def("wait_for_all_acked", &IoNode::wait_for_all_acked, py::arg("topic"), py::arg("timeout_s"))
    .def("subscription_count", &IoNode::subscription_count, py::arg("topic"))
    .def(
      "add_subscription", &IoNode::add_subscription, py::arg("topic"), py::arg("type"),
      py::arg("depth"), py::arg("reliable"), py::arg("transient_local"))
    .def("publisher_count", &IoNode::publisher_count, py::arg("topic"))
    .def("take", &IoNode::take, py::arg("topic"))
    .def("topic_names_and_types", &IoNode::topic_names_and_types)
    .def(
      "node_endpoints", &IoNode::node_endpoints, py::arg("node_name"), py::arg("node_namespace"));
}
