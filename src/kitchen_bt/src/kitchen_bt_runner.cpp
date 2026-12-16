// Runs the kitchen behaviour tree against the Gazebo simulation and explains what happened.
//
//   ros2 run kitchen_bt kitchen_bt_runner --scenario set     (or: clean, breakfast; set_for_two = breakfast)
//        [--tree FILE] [--log-dir DIR] [--groot] [--answers FILE]
//
// Every action node calls one robot skill on /kitchen_skills/execute (kitchen_skills.py) and
// records the skill's answer: what was done and why, or why it failed. A failure the tree reacts to
// carries a reason code in the skill's result JSON ({"reason": "item_gone", "object": ...}); the node
// puts it on its `reason` port. breakfast also asks the people (/kitchen/ask, served by
// kitchen_interaction.py); its questions hold no reasons, and the tree says nothing else to them. It
// plans with the task planner (skill make_plan) and carries the plan out action by action (PlanAction);
// the plan, and every replan, is published as a step of its own ("plan", "replan") before it is acted on.
// Before every action the step goes out on /kitchen_bt/step (std_msgs/String, JSON: step, path,
// skill, params, expected result), so a monitor can compare the expected result with the actual one
// (/kitchen_skills/events).
// The explanations come from kitchen_monitor.py (launch argument explain:=true): its events on
// /kitchen/events go into the .jsonl. Before each question and at the end of the run the runner asks
// it to catch up (/kitchen_monitor/sync) and waits for the events it names, so an event comes before
// the question that follows it. Without the monitor the run is the same, without explanations.
// --answers FILE starts kitchen_interaction.py in script mode with these answers and stops it at the
// end; without it, breakfast needs kitchen_interaction.py running in another terminal.
// The run produces
//   <log-dir>/<scenario>_<time>.jsonl            every node status change, step and skill answer
//   <log-dir>/<scenario>_<time>.btlog            for Groot2's log replay
//   <log-dir>/<scenario>_<time>_explanation.txt  the summary printed at the end
//   <log-dir>/<scenario>_<time>_interaction.log  what kitchen_interaction.py printed (--answers)
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/contrib/json.hpp>
#include <behaviortree_cpp/loggers/abstract_logger.h>
#include <behaviortree_cpp/loggers/bt_file_logger_v2.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <kitchen_interfaces/srv/ask.hpp>
#include <kitchen_interfaces/srv/skill.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

extern char** environ;

using json = nlohmann::json;
using Skill = kitchen_interfaces::srv::Skill;
using Ask = kitchen_interfaces::srv::Ask;
using StringMsg = std_msgs::msg::String;
using Trigger = std_srvs::srv::Trigger;
using Clock = std::chrono::steady_clock;

// A text field of a JSON object, or "" (absent, null or not text).
std::string textOf(const json& j, const std::string& key) {
  return j.is_object() && j.contains(key) && j[key].is_string() ? j[key].get<std::string>() : "";
}

// A yes/no field of a JSON object; false if absent or not a boolean.
bool flagOf(const json& j, const std::string& key) {
  return j.is_object() && j.contains(key) && j[key].is_boolean() && j[key].get<bool>();
}

// ------------------------------------------------------------------------------------------
// Explanation log

// One action of the run. `skill` is the robot skill, or for breakfast's other actions: ask (a question
// to the people), plan / replan (the plan the robot carries out next) and end_run (the run ends by a
// rule).
struct SkillStep {
  double time_s;
  std::string path, node, skill, message;
  bool success;
  json params, result;   // the result also on a failure: {"reason": code, "object": ..., ...} or {}
};

class ExplanationLog {
 public:
  explicit ExplanationLog(const std::filesystem::path& jsonl) : out_(jsonl), start_(Clock::now()) {}

  double elapsed() const {
    return std::chrono::duration<double>(Clock::now() - start_).count();
  }

  void write(const json& entry) {
    json e = entry;
    e["t"] = std::round(elapsed() * 10) / 10;
    out_ << e.dump() << "\n";
    out_.flush();
  }

  void skill(const std::string& path, const std::string& node, const std::string& skill,
             const json& params, bool success, const std::string& message,
             const json& result = json::object()) {
    steps_.push_back({elapsed(), path, node, skill, message, success, params, result});
    json entry = {{"event", "skill"}, {"node", node}, {"path", path}, {"skill", skill},
                  {"params", params}, {"success", success}, {"message", message}, {"result", result}};
    if (!success && !textOf(result, "reason").empty()) {
      entry["reason"] = textOf(result, "reason");
      entry["object"] = textOf(result, "object");
    }
    write(entry);
    std::cout << std::fixed << std::setprecision(0) << "[" << std::setw(4) << elapsed() << " s] "
              << (success ? "ok    " : "FAILED") << " " << node << ": " << message << std::endl;
  }

  // The run ends by one of the task's rules (EndRun): the summary gives it as the result.
  void end(const std::string& rule, const std::string& why) {
    end_rule_ = rule;
    end_why_ = why;
  }

  const std::vector<SkillStep>& steps() const { return steps_; }
  const std::string& endRule() const { return end_rule_; }
  const std::string& endWhy() const { return end_why_; }

 private:
  std::ofstream out_;
  Clock::time_point start_;
  std::vector<SkillStep> steps_;
  std::string end_rule_, end_why_;
};

// Records every status change of every node (JSONL) and the final status of each subtree.
class TransitionLogger : public BT::StatusChangeLogger {
 public:
  TransitionLogger(const BT::Tree& tree, std::shared_ptr<ExplanationLog> log)
      : BT::StatusChangeLogger(tree.rootNode()), log_(std::move(log)) {}

  void callback(BT::Duration, const BT::TreeNode& node, BT::NodeStatus prev,
                BT::NodeStatus status) override {
    if (status == BT::NodeStatus::IDLE) {
      return;
    }
    log_->write({{"event", "status"}, {"node", node.name()}, {"path", node.fullPath()},
                 {"type", node.registrationName()}, {"from", BT::toStr(prev)},
                 {"to", BT::toStr(status)}});
    if (node.registrationName() == "SubTree") {
      subtrees_[node.name()] = status;
    }
  }
  void flush() override {}

  const std::map<std::string, BT::NodeStatus>& subtrees() const { return subtrees_; }

 private:
  std::shared_ptr<ExplanationLog> log_;
  std::map<std::string, BT::NodeStatus> subtrees_;
};

// ------------------------------------------------------------------------------------------
// Action nodes: each calls one skill

struct Context {
  rclcpp::Node::SharedPtr node;
  rclcpp::Client<Skill>::SharedPtr client;
  rclcpp::Client<Ask>::SharedPtr ask;
  rclcpp::Client<Trigger>::SharedPtr sync;   // kitchen_monitor.py, if it runs
  rclcpp::Publisher<StringMsg>::SharedPtr steps;
  rclcpp::Subscription<StringMsg>::SharedPtr events;
  std::set<std::string> events_seen;          // ids of the explanation events received (and logged)
  std::shared_ptr<ExplanationLog> log;

  // Announces an action before it starts (/kitchen_bt/step and the JSONL log); `extra`: more fields
  // of the step (e.g. the plan action a skill carries out).
  void step(const BT::TreeNode& n, const std::string& skill, const json& params, const json& expected,
            const json& extra = json::object()) {
    json s = {{"step", n.name()}, {"path", n.fullPath()}, {"skill", skill}, {"params", params},
              {"expected", expected}, {"t", std::round(log->elapsed() * 10) / 10}};
    s.update(extra);
    StringMsg msg;
    msg.data = s.dump();
    steps->publish(msg);
    s.erase("t");
    s["event"] = "step";
    log->write(s);
  }

  // An explanation event of kitchen_monitor.py (/kitchen/events) goes into the JSONL log.
  void event(const std::string& data) {
    auto e = json::parse(data, nullptr, false);
    if (!e.is_object() || !log) {
      return;
    }
    events_seen.insert(textOf(e, "event_id"));
    json entry = {{"event", "explanation"}};
    entry.update(e);
    log->write(entry);
  }

  // Lets kitchen_monitor.py catch up with what has happened so far: it answers with the ids of the
  // events it has raised since the last call (JSON list), and this waits until they have arrived
  // here, so they are logged (and were said) before what follows. Returns at once if the monitor
  // does not run (explain:=false).
  void syncMonitor() {
    if (!sync->service_is_ready()) {
      return;
    }
    auto answer = sync->async_send_request(std::make_shared<Trigger::Request>());
    if (rclcpp::spin_until_future_complete(node, answer, std::chrono::seconds(3)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      log->write({{"event", "monitor"}, {"message", "kitchen_monitor.py did not answer the sync within 3 s"}});
      return;
    }
    auto ids = json::parse(answer.get()->message, nullptr, false);
    auto deadline = Clock::now() + std::chrono::seconds(2);
    for (const auto& id : ids.is_array() ? ids : json::array()) {
      while (id.is_string() && !events_seen.count(id.get<std::string>()) && Clock::now() < deadline) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      if (id.is_string() && !events_seen.count(id.get<std::string>())) {
        log->write({{"event", "monitor"}, {"message", "explanation event " + id.get<std::string>() +
                                                          " did not arrive within 2 s"}});
      }
    }
  }
};

std::vector<double> parseNumbers(const std::string& text) {
  std::vector<double> values;
  std::stringstream ss(text);
  std::string part;
  while (std::getline(ss, part, ';')) {
    values.push_back(std::stod(part));
  }
  return values;
}

std::vector<std::string> splitList(const std::string& text) {
  std::vector<std::string> parts;
  std::stringstream ss(text);
  std::string part;
  while (std::getline(ss, part, ';')) {
    if (!part.empty()) {
      parts.push_back(part);
    }
  }
  return parts;
}

// "a", "a and b", "a, b and c".
std::string joinedWords(const std::vector<std::string>& parts) {
  std::string out;
  for (size_t i = 0; i < parts.size(); ++i) {
    out += (i == 0 ? "" : i + 1 == parts.size() ? " and " : ", ") + parts[i];
  }
  return out;
}

// The options of a question: a;b;c, where a part from..to (e.g. 0..3) stands for the whole numbers
// from `from` to `to`.
std::vector<std::string> expandOptions(const std::vector<std::string>& parts) {
  static const std::regex range(R"((\d+)\.\.(\d+))");
  std::vector<std::string> options;
  std::smatch m;
  for (const auto& part : parts) {
    if (std::regex_match(part, m, range)) {
      for (int i = std::stoi(m[1].str()); i <= std::stoi(m[2].str()); ++i) {
        options.push_back(std::to_string(i));
      }
    } else {
      options.push_back(part);
    }
  }
  return options;
}

// A blackboard value as text: text as it is, a number rounded to whole units, yes / no.
std::string blackboardText(const BT::Blackboard& bb, const std::string& key) {
  auto value = bb.getAnyLocked(key);
  if (!value || value->empty()) {
    return "?";
  }
  if (value->isString()) {
    return value->cast<std::string>();
  }
  if (value->isType<bool>()) {
    return value->cast<bool>() ? "yes" : "no";
  }
  if (value->isNumber()) {
    std::ostringstream s;
    s << std::fixed << std::setprecision(0) << value->cast<double>();
    return s.str();
  }
  return "?";
}

// `text` with every ${key} replaced by the blackboard value of key; for a sentence, the first
// letter upper case ("${label} is ..." -> "The cheese is ...").
std::string fillIn(const BT::TreeNode& node, const std::string& text, bool sentence) {
  static const std::regex key(R"(\$\{([A-Za-z_][A-Za-z0-9_]*)\})");
  std::string out;
  size_t last = 0;
  for (auto it = std::sregex_iterator(text.begin(), text.end(), key); it != std::sregex_iterator(); ++it) {
    out += text.substr(last, it->position() - last);
    out += blackboardText(*node.config().blackboard, (*it)[1].str());
    last = it->position() + it->length();
  }
  out += text.substr(last);
  if (sentence && !out.empty()) {
    out[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(out[0])));
  }
  return out;
}

// Adds the `reason` output port to a node whose failure the tree reacts to.
BT::PortsList withReason(BT::PortsList ports) {
  ports.insert(BT::OutputPort<std::string>(
      "reason", "reason code of a failure from the result (item_gone, dropped, battery_empty); empty otherwise"));
  return ports;
}

class SkillAction : public BT::StatefulActionNode {
 public:
  SkillAction(const std::string& name, const BT::NodeConfig& config, std::shared_ptr<Context> ctx,
              std::string skill)
      : BT::StatefulActionNode(name, config), ctx_(std::move(ctx)), skill_(std::move(skill)) {}

 protected:
  virtual json params() { return json::object(); }
  // What the tree expects the skill to answer (published with the step).
  virtual json expected() { return {{"success", true}}; }
  // More fields of the step (published with it), e.g. the plan action carried out.
  virtual json stepExtra() { return json::object(); }
  virtual void onResult(const json&) {}
  // The skill to call; a node that stands for several skills (PlanAction) sets it in params().
  void setSkill(const std::string& skill) { skill_ = skill; }

  template <typename T>
  T input(const std::string& port) {
    auto value = getInput<T>(port);
    if (!value) {
      throw BT::RuntimeError("missing input [", port, "]: ", value.error());
    }
    return value.value();
  }

  BT::NodeStatus onStart() override {
    (void)setOutput("reason", std::string());   // nodes without the port ignore this
    try {
      params_ = params();
    } catch (const std::exception& e) {
      ctx_->log->skill(fullPath(), name(), skill_, {}, false, std::string("bad input: ") + e.what());
      return BT::NodeStatus::FAILURE;
    }
    ctx_->step(*this, skill_, params_, expected(), stepExtra());
    if (!ctx_->client->service_is_ready()) {
      ctx_->log->skill(fullPath(), name(), skill_, params_, false,
                       "the robot skills service is not running (kitchen_skills.py)");
      return BT::NodeStatus::FAILURE;
    }
    auto request = std::make_shared<Skill::Request>();
    request->skill = skill_;
    request->params_json = params_.dump();
    future_ = ctx_->client->async_send_request(request).share();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override {
    if (future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return BT::NodeStatus::RUNNING;
    }
    auto response = future_.get();
    // The result also on a failure: it carries the reason code the tree reacts to.
    auto result = json::parse(response->result_json.empty() ? "{}" : response->result_json, nullptr, false);
    if (!result.is_object()) {
      result = json::object();
    }
    ctx_->log->skill(fullPath(), name(), skill_, params_, response->success, response->message, result);
    if (!response->success) {
      (void)setOutput("reason", textOf(result, "reason"));
      return BT::NodeStatus::FAILURE;
    }
    onResult(result);
    return BT::NodeStatus::SUCCESS;
  }

  // A running skill cannot be interrupted; the tree only halts nodes that are not running here.
  void onHalted() override {}

 private:
  std::shared_ptr<Context> ctx_;
  std::string skill_;
  json params_;
  rclcpp::Client<Skill>::SharedFuture future_;
};

class MoveTorso : public SkillAction {
 public:
  MoveTorso(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "move_torso") {}
  static BT::PortsList providedPorts() { return {BT::InputPort<double>("height", "metres, 0-0.33")}; }
  json params() override { return {{"height", input<double>("height")}}; }
};

class ParkArms : public SkillAction {
 public:
  ParkArms(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "park_arms") {}
  static BT::PortsList providedPorts() { return {}; }
};

class NavigateTo : public SkillAction {
 public:
  NavigateTo(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "navigate") {}
  static BT::PortsList providedPorts() {
    return withReason({BT::InputPort<std::string>("place", "standing pose name from scene.yaml")});
  }
  json params() override { return {{"to", input<std::string>("place")}}; }
  json expected() override { return {{"success", true}, {"at", input<std::string>("place")}}; }
};

class LookAt : public SkillAction {
 public:
  LookAt(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "look_at") {}
  static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("target", "x;y;z (map)")}; }
  json params() override {
    auto p = parseNumbers(input<std::string>("target"));
    if (p.size() != 3) {
      throw BT::RuntimeError("target needs x;y;z");
    }
    return {{"x", p[0]}, {"y", p[1]}, {"z", p[2]}};
  }
};

class DetectObject : public SkillAction {
 public:
  DetectObject(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "detect") {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("object"), BT::OutputPort<std::string>("position", "x;y;z")};
  }
  json params() override { return {{"object", input<std::string>("object")}}; }
  json expected() override { return {{"success", true}, {"seen", input<std::string>("object")}}; }
  void onResult(const json& r) override {
    if (r.contains("x")) {
      std::ostringstream s;
      s << std::fixed << std::setprecision(3) << r["x"].get<double>() << ";" << r["y"].get<double>()
        << ";" << r["z"].get<double>();
      setOutput("position", s.str());
    }
  }
};

// Re-reads where the robot is before looking again. In the lab, the head was aimed with a stale
// robot pose, which made detection fail now and then; here the next LookAt uses this fresh pose.
class RefreshRobotPose : public SkillAction {
 public:
  RefreshRobotPose(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "state") {}
  static BT::PortsList providedPorts() { return {}; }
};

class PickObject : public SkillAction {
 public:
  PickObject(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "pick") {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("object")};
  }
  json params() override { return {{"object", input<std::string>("object")}}; }
  json expected() override { return {{"success", true}, {"holds", input<std::string>("object")}}; }
};

class PlaceObject : public SkillAction {
 public:
  PlaceObject(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "place") {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("object"), BT::InputPort<std::string>("goal", "x;y (map)"),
            BT::InputPort<std::string>("surface", "counter or island")};
  }
  json params() override {
    auto g = parseNumbers(input<std::string>("goal"));
    if (g.size() < 2) {
      throw BT::RuntimeError("goal needs x;y");
    }
    return {{"object", input<std::string>("object")}, {"x", g[0]}, {"y", g[1]},
            {"surface", input<std::string>("surface")}};
  }
  json expected() override {
    return {{"success", true}, {"object", input<std::string>("object")}, {"at", input<std::string>("goal")}};
  }
};

// Sets the carried object down at a named spot: the island spots of scene.yaml table_layout
// (seat_a.main, seat_a.side, ..., seat_d.main, seat_d.side, middle[0..4]) or set_aside on the counter.
class PlaceAtSpot : public SkillAction {
 public:
  PlaceAtSpot(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "place") {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("object"), BT::InputPort<std::string>("spot", "e.g. seat_a.main, middle[0]"),
            BT::OutputPort<std::string>("target", "x;y of the spot (map), for CheckObjectAt")};
  }
  json params() override { return {{"object", input<std::string>("object")}, {"spot", input<std::string>("spot")}}; }
  json expected() override {
    return {{"success", true}, {"object", input<std::string>("object")}, {"spot", input<std::string>("spot")}};
  }
  void onResult(const json& r) override {
    if (r.contains("target") && r["target"].is_array() && r["target"].size() == 2) {
      std::ostringstream s;
      s << std::fixed << std::setprecision(3) << r["target"][0].get<double>() << ";" << r["target"][1].get<double>();
      (void)setOutput("target", s.str());
    }
  }
};

// Takes an object out of its storage (fridge, drawer) after standing in front of it; see scene.yaml.
// `expired`: the item is past its best-before date (only known once it is taken out).
class TakeOut : public SkillAction {
 public:
  TakeOut(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "take_out") {}
  static BT::PortsList providedPorts() {
    return withReason({BT::InputPort<std::string>("object"),
                       BT::OutputPort<bool>("expired", "past its best-before date")});
  }
  json params() override { return {{"object", input<std::string>("object")}}; }
  json expected() override {
    return {{"success", true}, {"holds", input<std::string>("object")}, {"expired", false}};
  }
  void onResult(const json& r) override {
    (void)setOutput("expired", flagOf(r, "expired"));
  }
};

// Puts the carried object back into its storage.
class PutAway : public SkillAction {
 public:
  PutAway(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "put_away") {}
  static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("object")}; }
  json params() override { return {{"object", input<std::string>("object")}}; }
  json expected() override { return {{"success", true}, {"stored", input<std::string>("object")}}; }
};

class CheckObjectAt : public SkillAction {
 public:
  CheckObjectAt(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "object_pose") {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("object"), BT::InputPort<std::string>("goal", "x;y (map)"),
            BT::InputPort<double>("tolerance", 0.05, "metres")};
  }
  json params() override {
    auto g = parseNumbers(input<std::string>("goal"));
    if (g.size() < 2) {
      throw BT::RuntimeError("goal needs x;y");
    }
    return {{"object", input<std::string>("object")}, {"x", g[0]}, {"y", g[1]},
            {"tolerance", input<double>("tolerance")}};
  }
  json expected() override { return {{"success", true}, {"within_m", input<double>("tolerance")}}; }
};

// One action of a plan of the task planner (kitchen_planner.py; `action`: its JSON, from a LoopString
// over the plan's actions) carried out by the robot skill for it: drive -> navigate, take-out -> take_out,
// set-down -> place (at the item's island spot), inspect -> inspect. Outputs what the tree reacts to:
// the action (act), the item it takes out, sets down or carries (object, label), expired (take-out),
// the spot's x;y (target, set-down) and a failure's reason code (item_gone, dropped).
class PlanAction : public SkillAction {
 public:
  PlanAction(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "plan_action") {}
  static BT::PortsList providedPorts() {
    return withReason({BT::InputPort<std::string>("action", "one action of make_plan's actions (JSON)"),
                       BT::OutputPort<std::string>("act", "drive, take-out, set-down or inspect"),
                       BT::OutputPort<std::string>("object", "the item it takes out, sets down or carries; empty if none"),
                       BT::OutputPort<std::string>("label", "that item in words (the milk); empty if none"),
                       BT::OutputPort<bool>("expired", "take-out: the item is past its best-before date"),
                       BT::OutputPort<std::string>("target", "set-down: x;y of the spot (map), for CheckObjectAt")});
  }

 protected:
  json params() override {
    setSkill("plan_action");
    action_ = json::parse(input<std::string>("action"), nullptr, false);
    auto act = textOf(action_, "action");
    auto object = textOf(action_, "object").empty() ? textOf(action_, "carrying") : textOf(action_, "object");
    (void)setOutput("act", act);
    (void)setOutput("object", object);
    (void)setOutput("label", textOf(action_, "label"));
    (void)setOutput("expired", false);
    (void)setOutput("target", std::string());
    if (act == "drive") {
      setSkill("navigate");
      return {{"to", textOf(action_, "to")}};
    }
    if (act == "take-out") {
      setSkill("take_out");
      return {{"object", object}};
    }
    if (act == "set-down") {
      setSkill("place");
      return {{"object", object}, {"spot", textOf(action_, "spot")}};
    }
    if (act == "inspect") {
      setSkill("inspect");
      return {{"place", textOf(action_, "place")}};
    }
    throw BT::RuntimeError("not a plan action: ", input<std::string>("action"));
  }
  json expected() override {
    auto act = textOf(action_, "action");
    if (act == "drive") {
      return {{"success", true}, {"at", textOf(action_, "to")}};
    }
    if (act == "take-out") {
      return {{"success", true}, {"holds", textOf(action_, "object")}, {"expired", false}};
    }
    if (act == "set-down") {
      return {{"success", true}, {"object", textOf(action_, "object")}, {"spot", textOf(action_, "spot")}};
    }
    return {{"success", true}, {"place", textOf(action_, "place")}, {"missing", json::array()}};
  }
  json stepExtra() override { return {{"plan_action", textOf(action_, "pddl")}}; }
  void onResult(const json& r) override {
    if (textOf(action_, "action") == "take-out") {
      (void)setOutput("expired", flagOf(r, "expired"));
    }
    if (r.contains("target") && r["target"].is_array() && r["target"].size() == 2) {
      std::ostringstream s;
      s << std::fixed << std::setprecision(3) << r["target"][0].get<double>() << ";" << r["target"][1].get<double>();
      (void)setOutput("target", s.str());
    }
  }

 private:
  json action_;
};

// make_plan (kitchen_planner.py, through the skills server): plans the breakfast table for the people's
// answers (people, cereal) and decisions (switches, declined) from what the robot knows, or as if every
// object were there (assume_present: what a whole run needs), or replans the rest of the plan in force
// without an item (replan: items, drop). Outputs the plan (JSON), its actions as queues for LoopString
// (JSON each: every action, and the inspection tour alone), the items with their spots, the battery it
// needs, whether nobody can be served, and the first open problem: people who cannot have the meal they
// wanted, can have the other one and have not decided yet (check_first: what the other meal needs for
// them has not been checked yet).
class MakePlan : public SkillAction {
 public:
  MakePlan(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "make_plan") {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("purpose", "", "what the plan is for: battery, inspection, plan, check, replan"),
            BT::InputPort<std::string>("people", "", "how many are eating (1-4)"),
            BT::InputPort<std::string>("cereal", "0", "how many of them want cereal with milk"),
            BT::InputPort<std::string>("switches", "", "meals whose problem the people accepted the other meal for, a;b;"),
            BT::InputPort<std::string>("declined", "", "meals whose problem the people declined the other meal for"),
            BT::InputPort<bool>("assume_present", false, "plan as if every object were there"),
            BT::InputPort<std::string>("compare_without", "", "conditions to plan the serving without as well, "
                                                              "to compare (perishables_last)"),
            BT::InputPort<bool>("replan", false, "replan the rest of `items` without `drop` (and what needs it)"),
            BT::InputPort<std::string>("drop", "", "replan: the item the people go on without"),
            BT::BidirectionalPort<std::string>("items", "the plan's items and their spots (JSON); replan: the plan in force"),
            BT::OutputPort<std::string>("plan", "make_plan's result (JSON)"),
            BT::OutputPort<BT::SharedQueue<std::string>>("actions", "every action of the plan in order (JSON each)"),
            BT::OutputPort<BT::SharedQueue<std::string>>("inspection", "the plan's inspection tour (JSON each)"),
            BT::OutputPort<double>("battery_needed", "percent the plan needs (with 20 % margin)"),
            BT::OutputPort<bool>("nobody_left", "nobody can be served: no item to set"),
            BT::OutputPort<std::string>("problems_text", "the problems in words"),
            BT::OutputPort<bool>("open_problem", "people cannot have the meal they wanted, can have the other one, "
                                                 "and have not decided"),
            BT::OutputPort<bool>("check_first", "open problem: what the other meal needs is not checked yet"),
            BT::OutputPort<std::string>("problem_meal", "open problem: the meal they wanted (scene.yaml id)"),
            BT::OutputPort<std::string>("wanted", "open problem: that meal's short name (cereal)"),
            BT::OutputPort<std::string>("other_name", "open problem: the other meal's name (bread and cheese)"),
            BT::OutputPort<int>("affected", "open problem: how many people"),
            BT::OutputPort<std::string>("affected_words", "open problem: how many, in words (two)")};
  }

 protected:
  json params() override {
    json p = {{"purpose", getInput<std::string>("purpose").value_or("")}};
    if (getInput<bool>("replan").value_or(false)) {
      auto items = json::parse(input<std::string>("items"), nullptr, false);
      if (!items.is_object()) {
        throw BT::RuntimeError("items is not a JSON object of item -> spot");
      }
      auto drop = getInput<std::string>("drop").value_or("");
      p["items"] = items;
      p["drop"] = drop.empty() ? json::array() : json::array({drop});
      return p;
    }
    p["people"] = std::stoi(input<std::string>("people"));
    p["cereal"] = std::stoi(getInput<std::string>("cereal").value_or("0"));
    p["switches"] = splitList(getInput<std::string>("switches").value_or(""));
    p["declined"] = splitList(getInput<std::string>("declined").value_or(""));
    if (getInput<bool>("assume_present").value_or(false)) {
      p["assume_present"] = true;
    }
    auto compare = splitList(getInput<std::string>("compare_without").value_or(""));
    if (!compare.empty()) {
      p["compare_without"] = compare;
    }
    return p;
  }

  void onResult(const json& r) override {
    static const std::vector<std::string> number_words = {"no", "one", "two", "three", "four"};
    (void)setOutput("plan", r.dump());
    auto all = std::make_shared<std::deque<std::string>>();
    auto tour = std::make_shared<std::deque<std::string>>();
    size_t touring = r.value("inspection", json::object()).value("actions", 0);
    for (const auto& a : r.value("actions", json::array())) {
      if (all->size() < touring) {
        tour->push_back(a.dump());
      }
      all->push_back(a.dump());
    }
    (void)setOutput("actions", all);
    (void)setOutput("inspection", tour);
    auto items = r.value("items", json::object());
    (void)setOutput("items", items.dump());
    (void)setOutput("nobody_left", items.empty());
    (void)setOutput("battery_needed", r.value("battery_needed", 0.0));
    json open;
    std::vector<std::string> texts;
    for (const auto& p : r.value("problems", json::array())) {
      auto seats = p.value("people", std::vector<std::string>{});
      auto missing = p.value("missing", std::vector<std::string>{});
      texts.push_back(textOf(p, "name") + " for " + joinedWords(seats) + " (" + joinedWords(missing) + " missing)");
      if (open.is_null() && flagOf(p, "other_possible") && !flagOf(p, "switched") && !flagOf(p, "declined")) {
        open = p;
      }
    }
    std::string problems;
    for (const auto& t : texts) {
      problems += (problems.empty() ? "" : "; ") + t;
    }
    (void)setOutput("problems_text", problems);
    (void)setOutput("open_problem", !open.is_null());
    (void)setOutput("check_first", !open.is_null() && !open.value("other_places", json::array()).empty());
    if (!open.is_null()) {
      int affected = static_cast<int>(open.value("people", json::array()).size());
      (void)setOutput("problem_meal", textOf(open, "meal"));
      (void)setOutput("wanted", textOf(open, "short_name"));
      (void)setOutput("other_name", textOf(open, "other_name"));
      (void)setOutput("affected", affected);
      (void)setOutput("affected_words", affected < static_cast<int>(number_words.size())
                                            ? number_words[affected] : std::to_string(affected));
    }
  }
};

// Publishes the plan the robot is about to carry out as a step of its own, before the plan's first action
// (/kitchen_bt/step and the JSONL: skill "plan", or "replan" with why), and records it for the summary.
class PublishPlan : public BT::SyncActionNode {
 public:
  PublishPlan(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("plan", "MakePlan's plan (JSON)"),
            BT::InputPort<std::string>("kind", "plan", "plan or replan"),
            BT::InputPort<std::string>("why", "", "replan: why, in words; ${key} as in AskQuestion")};
  }

  BT::NodeStatus tick() override {
    auto kind = getInput<std::string>("kind").value_or("plan");
    auto plan = json::parse(getInput<std::string>("plan").value_or(""), nullptr, false);
    if (!plan.is_object()) {
      ctx_->log->skill(fullPath(), name(), kind, {}, false, "no plan to publish");
      return BT::NodeStatus::FAILURE;
    }
    auto why = fillIn(*this, getInput<std::string>("why").value_or(""), false);
    json params = {{"plan", plan}};
    if (!why.empty()) {
      params["reason"] = why;
    }
    auto actions = plan.value("actions", json::array()).size();
    ctx_->step(*this, kind, params, {{"actions", actions}});
    std::ostringstream m;
    m << std::fixed << std::setprecision(1) << kind << (why.empty() ? "" : " (" + why + ")") << ": " << actions
      << " actions for " << plan.value("items", json::object()).size() << " items, " << plan.value("driving_m", 0.0)
      << " m to drive";
    if (!textOf(plan, "engine").empty()) {
      m << std::setprecision(2) << ", " << textOf(plan, "engine") << " in " << plan.value("solve_time_s", 0.0) << " s";
    }
    std::vector<std::string> conditions = plan.value("conditions", std::vector<std::string>{});
    m << std::setprecision(1) << ", conditions: " << (conditions.empty() ? "none" : joinedWords(conditions))
      << ", battery needed " << plan.value("battery_needed", 0.0) << " %";
    ctx_->log->skill(fullPath(), name(), kind, why.empty() ? json::object() : json{{"reason", why}}, true, m.str(), plan);
    return BT::NodeStatus::SUCCESS;
  }

 private:
  std::shared_ptr<Context> ctx_;
};

// The simulated battery's level (percent).
class CheckBattery : public SkillAction {
 public:
  CheckBattery(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "battery") {}
  static BT::PortsList providedPorts() { return {BT::OutputPort<double>("level", "percent")}; }
  void onResult(const json& r) override {
    if (r.contains("level") && r["level"].is_number()) {
      (void)setOutput("level", r["level"].get<double>());
    }
  }
};

// Drives to the charging station and charges to 100 %.
class Charge : public SkillAction {
 public:
  Charge(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : SkillAction(n, c, ctx, "charge") {}
  static BT::PortsList providedPorts() { return {}; }
  json expected() override { return {{"success", true}, {"level", 100}}; }
};

// Asks the people a question (/kitchen/ask, kitchen_interaction.py). `answer` is one of the
// options, or empty if nobody answered in time; the node succeeds either way and the tree decides
// what an answer (or none) means. ${key} in the text is replaced by the blackboard value of key.
// Before asking, it lets kitchen_monitor.py catch up, so the explanation of why the question comes
// is out first.
class AskQuestion : public BT::StatefulActionNode {
 public:
  AskQuestion(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("question_id", "Q1..Q5 (scene.yaml questions)"),
            BT::InputPort<std::string>("text", "the question; ${key}: a blackboard value"),
            BT::InputPort<std::string>("options", std::string(),
                                       "a;b, a range from..to (0..${people}: 0 to that number); "
                                       "empty: the ones scene.yaml lists"),
            BT::InputPort<double>("timeout_s", 30.0, "no answer after this counts as none"),
            BT::OutputPort<std::string>("answer", "the answer, empty if none")};
  }

 protected:
  BT::NodeStatus onStart() override {
    ctx_->syncMonitor();
    request_ = std::make_shared<Ask::Request>();
    request_->question_id = getInput<std::string>("question_id").value_or("");
    request_->text = fillIn(*this, getInput<std::string>("text").value_or(""), true);
    request_->options = expandOptions(splitList(fillIn(*this, getInput<std::string>("options").value_or(""), false)));
    request_->timeout_s = getInput<double>("timeout_s").value_or(30.0);
    params_ = {{"question_id", request_->question_id}, {"text", request_->text},
               {"options", request_->options}, {"timeout_s", request_->timeout_s}};
    json expected = {{"answered", true}};
    if (!request_->options.empty()) {
      expected["one_of"] = request_->options;
    }
    ctx_->step(*this, "ask", params_, expected);
    if (!ctx_->ask->service_is_ready()) {
      ctx_->log->skill(fullPath(), name(), "ask", params_, false,
                       "nobody can be asked: /kitchen/ask is not served (kitchen_interaction.py)");
      return BT::NodeStatus::FAILURE;
    }
    future_ = ctx_->ask->async_send_request(request_).share();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override {
    if (future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return BT::NodeStatus::RUNNING;
    }
    auto response = future_.get();
    std::string answer = response->answered ? response->answer : "";
    std::ostringstream message;
    message << "asked " << request_->question_id << " \"" << request_->text << "\": "
            << (response->answered ? "answer \"" + answer + "\""
                                   : "no answer within " + std::to_string(int(request_->timeout_s)) + " s");
    ctx_->log->skill(fullPath(), name(), "ask", params_, true, message.str(),
                     {{"question_id", request_->question_id}, {"text", request_->text},
                      {"answer", answer}, {"answered", response->answered}});
    (void)setOutput("answer", answer);
    return BT::NodeStatus::SUCCESS;
  }

  void onHalted() override {}

 private:
  std::shared_ptr<Context> ctx_;
  Ask::Request::SharedPtr request_;
  json params_;
  rclcpp::Client<Ask>::SharedFuture future_;
};

// Ends the run by one of the task's rules: records the rule and why, and fails so that the tree
// stops. The summary gives the rule as the result; telling the people why is kitchen_monitor.py's.
class EndRun : public BT::SyncActionNode {
 public:
  EndRun(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<Context> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("rule", "e.g. rule R4, no answer"),
            BT::InputPort<std::string>("text", "why, in words; ${key} as in AskQuestion")};
  }

  BT::NodeStatus tick() override {
    ctx_->syncMonitor();   // the events that lead to the end (e.g. both meals' R6) are logged before it
    auto rule = getInput<std::string>("rule").value_or("");
    auto why = fillIn(*this, getInput<std::string>("text").value_or(""), false);
    ctx_->step(*this, "end_run", {{"rule", rule}, {"why", why}}, {{"run_ends", true}});
    ctx_->log->end(rule, why);
    ctx_->log->skill(fullPath(), name(), "end_run", {{"rule", rule}}, true,
                     "ends the run (" + rule + "): " + why);
    return BT::NodeStatus::FAILURE;
  }

 private:
  std::shared_ptr<Context> ctx_;
};

// ------------------------------------------------------------------------------------------
// The explanation printed at the end

// The task step a node belongs to: the outermost subtree in its path
// ("transport_milk::7/find_and_take::9/detect_object::12" -> transport_milk).
std::string subtreeOf(const std::string& path, const std::map<std::string, BT::NodeStatus>& subtrees) {
  std::stringstream ss(path);
  std::string segment;
  while (std::getline(ss, segment, '/')) {
    auto name = segment.substr(0, segment.find("::"));
    if (subtrees.count(name)) {
      return name;
    }
  }
  return "main tree";
}

// breakfast: who eats what (the newest plan of the table: make_plan with the people's request), the plan
// and every replan the robot carried out (their actions numbered), and what was set at each seat.
std::string breakfastSummary(const ExplanationLog& log) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(1);
  json table;
  for (const auto& s : log.steps()) {
    if (s.skill == "make_plan" && s.success && s.result.contains("seats") && textOf(s.result, "purpose") == "plan") {
      table = s.result;
    }
  }
  out << "\nWho eats what?\n";
  if (table.is_null()) {
    out << "  (the table was not planned)\n";
  } else {
    auto names = table.value("meal_names", json::object());
    auto meal_name = [&names](const json& meal) {
      return meal.is_string() ? names.value(meal.get<std::string>(), meal.get<std::string>()) : std::string("nothing");
    };
    int people = table.value("people", 0), cereal = table.value("cereal", 0);
    out << "  " << people << (people == 1 ? " person" : " people") << " eating, " << cereal
        << " of them wanted cereal with milk\n";
    for (const auto& seat : table.value("seats", json::array())) {
      auto id = textOf(seat, "seat");
      auto meal = seat.value("meal", json());
      out << "  " << id << ": " << meal_name(meal);
      if (flagOf(seat, "switched") || meal.is_null()) {
        out << " (wanted " << meal_name(seat.value("wants", json()));
        for (const auto& prob : table.value("problems", json::array())) {
          auto who = prob.value("people", std::vector<std::string>{});
          if (std::find(who.begin(), who.end(), id) == who.end()) {
            continue;
          }
          if (textOf(prob, "kind") == "meal_missing") {
            out << ": " << joinedWords(prob.value("missing", std::vector<std::string>{})) << " missing";
          } else {   // not_enough: too few of a kind for everyone ({kind: {have, need}})
            std::vector<std::string> few;
            auto shortfall = prob.value("short", json::object());   // kept: items() refers to it
            for (const auto& [kind, n] : shortfall.items()) {
              few.push_back(kind + "s (" + std::to_string(n.value("have", 0)) + " for " + std::to_string(n.value("need", 0)) + ")");
            }
            out << ": too few " << joinedWords(few);
          }
          out << (flagOf(prob, "switched")   ? ", the people agreed to the other meal"
                  : flagOf(prob, "declined") ? ", the people declined the other meal"
                                             : ", the other meal could not be made either");
        }
        out << ")";
      }
      out << "\n";
    }
  }
  int plans = 0;
  json last_plan;
  for (const auto& s : log.steps()) {
    if ((s.skill != "plan" && s.skill != "replan") || !s.success) {
      continue;
    }
    ++plans;
    last_plan = s.result;
    auto actions = s.result.value("actions", json::array());
    out << "\n" << (s.skill == "plan" ? "The plan" : "Replan") << " (at " << std::setprecision(0) << s.time_s
        << " s" << (textOf(s.params, "reason").empty() ? "" : ", after " + textOf(s.params, "reason")) << "): "
        << actions.size() << " actions, " << std::setprecision(1) << s.result.value("driving_m", 0.0)
        << " m to drive, " << textOf(s.result, "engine") << " in " << std::setprecision(2)
        << s.result.value("solve_time_s", 0.0) << " s, battery needed " << std::setprecision(1)
        << s.result.value("battery_needed", 0.0) << " %\n";
    int n = 0;
    for (const auto& a : actions) {
      out << "  " << std::setw(3) << ++n << ". " << textOf(a, "pddl") << "\n";
    }
  }
  if (plans == 0) {
    return out.str();
  }
  std::map<std::string, std::vector<std::string>> at_seat;
  std::vector<std::string> aside;
  int set = 0;
  for (const auto& s : log.steps()) {
    if (s.skill != "place" || !s.success) {
      continue;
    }
    auto spot = textOf(s.params, "spot"), object = textOf(s.params, "object");
    if (spot == "set_aside") {
      aside.push_back(object);
      continue;
    }
    ++set;
    auto dot = spot.find('.');
    at_seat[dot == std::string::npos ? "middle" : spot.substr(0, dot)].push_back(object);
  }
  out << "\nWhat was set? " << set << " of the " << last_plan.value("items", json::object()).size()
      << " items of the last plan\n";
  for (const auto& [where, objects] : at_seat) {
    out << "  " << where << ": " << joinedWords(objects) << "\n";
  }
  if (!aside.empty()) {
    out << "  set aside on the counter (expired): " << joinedWords(aside) << "\n";
  }
  return out.str();
}

std::string explain(const std::string& scenario, BT::NodeStatus result, const ExplanationLog& log,
                    const std::map<std::string, BT::NodeStatus>& subtrees) {
  static const std::map<std::string, std::string> titles = {
      {"set", "set the table"}, {"clean", "clean the table"}, {"breakfast", "set the breakfast table"}};
  std::ostringstream out;
  out << std::fixed << std::setprecision(0);
  out << "What did the robot do? (" << titles.at(scenario) << ")\n";
  std::string current;
  for (const auto& s : log.steps()) {
    if (!s.success) {
      continue;
    }
    auto part = subtreeOf(s.path, subtrees);
    if (part != current) {
      out << "  " << part << ":\n";
      current = part;
    }
    out << "    [" << std::setw(4) << s.time_s << " s] " << s.message << "\n";
  }
  out << "\nDid anything go wrong, and why?\n";
  bool any = false;
  for (const auto& s : log.steps()) {
    auto part = subtreeOf(s.path, subtrees);
    if (s.success && s.skill == "take_out" && flagOf(s.result, "expired")) {   // breakfast, rule D1
      any = true;
      out << "  - " << part << " / " << s.node << " at " << s.time_s << " s: "
          << textOf(s.params, "object") << " has expired (best before " << textOf(s.result, "expiry")
          << ", today " << textOf(s.result, "today") << ")\n"
          << "    -> not served: an expired item is put aside on the counter (rule D1)\n";
    }
    if (s.success) {
      continue;
    }
    any = true;
    auto it = subtrees.find(part);
    bool recovered = it != subtrees.end() && it->second == BT::NodeStatus::SUCCESS;
    auto reason = textOf(s.result, "reason"), object = textOf(s.result, "object");
    out << "  - " << part << " / " << s.node << " at " << s.time_s << " s: " << s.message << "\n";
    if (!reason.empty()) {
      out << "    reason: " << reason << (object.empty() ? "" : " (" + object + ")") << "\n";
    }
    out << "    -> "
        << (!recovered ? "not recovered: the task stopped here"
            : reason.empty() ? "recovered: the tree's fallback tried again and the step succeeded"
                             : "handled: the tree reacted to " + reason + " (see the questions) and went on")
        << "\n";
  }
  if (!any) {
    out << "  Nothing went wrong.\n";
  }
  bool asked = false;
  for (const auto& s : log.steps()) {
    if (s.skill == "ask" && s.success) {
      if (!asked) {
        out << "\nWhat did the robot ask?\n";
        asked = true;
      }
      out << "  [" << std::setw(4) << s.time_s << " s] " << textOf(s.result, "question_id") << " \""
          << textOf(s.result, "text") << "\" -> "
          << (flagOf(s.result, "answered") ? textOf(s.result, "answer") : "(no answer)") << "\n";
    }
  }
  if (scenario == "breakfast") {
    out << breakfastSummary(log);
  }
  if (!log.endRule().empty()) {
    out << "\nResult: ENDED (" << log.endRule() << ") after " << log.elapsed() << " s: " << log.endWhy() << "\n";
  } else {
    out << "\nResult: " << (result == BT::NodeStatus::SUCCESS ? "SUCCESS" : "FAILURE") << " after "
        << log.elapsed() << " s\n";
  }
  for (const auto& s : log.steps()) {
    if (s.skill == "object_pose") {
      out << "  " << (s.success ? "ok  " : "FAIL") << " " << s.message << "\n";
    }
  }
  return out.str();
}

// ------------------------------------------------------------------------------------------
// kitchen_interaction.py in script mode (--answers)

// Starts it with the answers file; what it prints goes to `output`. Returns its pid, or -1.
pid_t startInteraction(const std::filesystem::path& answers, const std::filesystem::path& output) {
  std::string exe = ament_index_cpp::get_package_prefix("kitchen_gazebo") + "/lib/kitchen_gazebo/kitchen_interaction.py";
  std::string ros_args = "--ros-args", p = "-p", param = "answers_file:=" + answers.string();
  std::vector<char*> argv = {exe.data(), ros_args.data(), p.data(), param.data(), nullptr};
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addopen(&actions, 1, output.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
  posix_spawn_file_actions_adddup2(&actions, 1, 2);
  pid_t pid = -1;
  int error = posix_spawn(&pid, exe.c_str(), &actions, nullptr, argv.data(), environ);
  posix_spawn_file_actions_destroy(&actions);
  return error == 0 ? pid : -1;
}

void stopInteraction(pid_t pid) {
  if (pid <= 0) {
    return;
  }
  kill(pid, SIGINT);
  for (int i = 0; i < 50; ++i) {   // up to 5 s
    if (waitpid(pid, nullptr, WNOHANG) == pid) {
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  kill(pid, SIGKILL);
  waitpid(pid, nullptr, 0);
}

// ------------------------------------------------------------------------------------------

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto args = rclcpp::remove_ros_arguments(argc, argv);
  std::string scenario = "set";
  std::string tree_file = ament_index_cpp::get_package_share_directory("kitchen_bt") +
                          "/behavior_trees/kitchen_tasks.xml";
  std::filesystem::path log_dir = std::filesystem::path(std::getenv("HOME")) / "kitchen_bt_runs";
  std::filesystem::path answers;
  bool groot = false;
  for (size_t i = 1; i < args.size(); ++i) {
    if (args[i] == "--scenario" && i + 1 < args.size()) {
      scenario = args[++i];
    } else if (args[i] == "--tree" && i + 1 < args.size()) {
      tree_file = args[++i];
    } else if (args[i] == "--log-dir" && i + 1 < args.size()) {
      log_dir = args[++i];
    } else if (args[i] == "--answers" && i + 1 < args.size()) {
      answers = std::filesystem::absolute(args[++i]);
    } else if (args[i] == "--groot") {
      groot = true;
    } else {
      std::cerr << "usage: kitchen_bt_runner [--scenario set|clean|breakfast|set_for_two] [--tree FILE] "
                   "[--log-dir DIR] [--groot] [--answers FILE]\n";
      return 2;
    }
  }
  if (scenario == "set_for_two") {   // the former scenario, now a name of breakfast
    std::cout << "set_for_two runs the scenario breakfast" << std::endl;
    scenario = "breakfast";
  }
  const std::map<std::string, std::string> trees = {
      {"set", "SetTable"}, {"clean", "CleanTable"}, {"breakfast", "Breakfast"}};
  if (!trees.count(scenario)) {
    std::cerr << "--scenario must be set, clean or breakfast (set_for_two = breakfast)\n";
    return 2;
  }
  if (!answers.empty() && !std::filesystem::is_regular_file(answers)) {
    std::cerr << "--answers: no such file " << answers << "\n";
    return 2;
  }

  auto node = rclcpp::Node::make_shared("kitchen_bt");
  auto ctx = std::make_shared<Context>();
  ctx->node = node;
  ctx->client = node->create_client<Skill>("/kitchen_skills/execute");
  ctx->ask = node->create_client<Ask>("/kitchen/ask");
  ctx->steps = node->create_publisher<StringMsg>("/kitchen_bt/step", 10);
  ctx->sync = node->create_client<Trigger>("/kitchen_monitor/sync");
  Context* c = ctx.get();
  ctx->events = node->create_subscription<StringMsg>(
      "/kitchen/events", 50, [c](const StringMsg::SharedPtr msg) { c->event(msg->data); });
  std::cout << "waiting for the robot skills (/kitchen_skills/execute) ..." << std::endl;
  if (!ctx->client->wait_for_service(std::chrono::seconds(120))) {
    std::cerr << "kitchen_skills.py is not running: ros2 launch kitchen_gazebo kitchen_tasks.launch.py\n";
    return 1;
  }

  std::filesystem::create_directories(log_dir);
  char stamp[32];
  auto now = std::time(nullptr);
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
  auto stem = log_dir / (scenario + "_" + stamp);

  // The people's side: kitchen_interaction.py, started here in script mode or already running.
  pid_t interaction = -1;
  if (!answers.empty()) {
    if (ctx->ask->wait_for_service(std::chrono::seconds(2))) {
      std::cerr << "kitchen_interaction.py is already running; stop it, or leave out --answers\n";
      return 2;
    }
    interaction = startInteraction(answers, stem.string() + "_interaction.log");
    if (interaction < 0) {
      std::cerr << "could not start kitchen_interaction.py\n";
      return 1;
    }
    std::cout << "kitchen_interaction.py answers from " << answers.string() << " (its output: "
              << stem.string() << "_interaction.log)" << std::endl;
  }
  if (scenario == "breakfast" && !ctx->ask->wait_for_service(std::chrono::seconds(30))) {
    std::cerr << "nobody can answer the robot's questions: start kitchen_interaction.py "
                 "(ros2 run kitchen_gazebo kitchen_interaction.py) or use --answers FILE\n";
    stopInteraction(interaction);
    return 1;
  }
  ctx->log = std::make_shared<ExplanationLog>(stem.string() + ".jsonl");

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<MoveTorso>("MoveTorso", ctx);
  factory.registerNodeType<ParkArms>("ParkArms", ctx);
  factory.registerNodeType<NavigateTo>("NavigateTo", ctx);
  factory.registerNodeType<LookAt>("LookAt", ctx);
  factory.registerNodeType<DetectObject>("DetectObject", ctx);
  factory.registerNodeType<RefreshRobotPose>("RefreshRobotPose", ctx);
  factory.registerNodeType<PickObject>("PickObject", ctx);
  factory.registerNodeType<PlaceObject>("PlaceObject", ctx);
  factory.registerNodeType<TakeOut>("TakeOut", ctx);
  factory.registerNodeType<PutAway>("PutAway", ctx);
  factory.registerNodeType<CheckObjectAt>("CheckObjectAt", ctx);
  factory.registerNodeType<PlaceAtSpot>("PlaceAtSpot", ctx);
  factory.registerNodeType<CheckBattery>("CheckBattery", ctx);
  factory.registerNodeType<Charge>("Charge", ctx);
  factory.registerNodeType<MakePlan>("MakePlan", ctx);
  factory.registerNodeType<PlanAction>("PlanAction", ctx);
  factory.registerNodeType<PublishPlan>("PublishPlan", ctx);
  factory.registerNodeType<AskQuestion>("AskQuestion", ctx);
  factory.registerNodeType<EndRun>("EndRun", ctx);
  factory.registerBehaviorTreeFromFile(tree_file);
  auto tree = factory.createTree(trees.at(scenario));

  BT::FileLogger2 file_logger(tree, stem.string() + ".btlog");
  TransitionLogger transitions(tree, ctx->log);
  std::unique_ptr<BT::Groot2Publisher> groot_publisher;
  if (groot) {
    groot_publisher = std::make_unique<BT::Groot2Publisher>(tree, 1667);
    std::cout << "Groot2: connect to localhost:1667" << std::endl;
  }
  ctx->log->write({{"event", "start"}, {"scenario", scenario}, {"tree", tree_file},
                   {"answers", answers.string()}});

  auto status = tree.tickOnce();
  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
    rclcpp::spin_some(node);
    tree.sleep(std::chrono::milliseconds(20));
    status = tree.tickOnce();
  }
  ctx->syncMonitor();   // the events of the run's last steps (e.g. R6, R4) into the log

  auto text = explain(scenario, status, *ctx->log, transitions.subtrees());
  ctx->log->write({{"event", "end"}, {"result", BT::toStr(status)}, {"end_rule", ctx->log->endRule()}});
  std::ofstream(stem.string() + "_explanation.txt") << text;
  std::cout << "\n" << text << "\nlogs: " << stem.string() << ".{jsonl,btlog} and _explanation.txt" << std::endl;
  stopInteraction(interaction);
  rclcpp::shutdown();
  return status == BT::NodeStatus::SUCCESS ? 0 : 1;
}
