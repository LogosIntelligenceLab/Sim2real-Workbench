#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <csignal>
#include <iostream>
#include <regex>
#include <future>
#include <map>
#include "http.hpp"
#include "runner.hpp"
#include "workbench.hpp"

namespace wb {

void Workbench::run(const std::string& host, int port) {
  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);
  int listener = tcp_listener(host, port);
  std::cout << "Workbench http://" << host << ":" << port << "\n";
  // Keep ROS links alive until every HTTP and viewer worker has returned.
  // The listener owns the descriptors so shutdown cannot target a reused fd.
  std::map<int, std::future<void>> clients;
  while (!stopping) {
    for (auto it = clients.begin(); it != clients.end();) {
      if (it->second.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        close(it->first);
        it = clients.erase(it);
      } else ++it;
    }
    pollfd p{listener, POLLIN, 0};
    if (poll(&p, 1, 200) <= 0) continue;
    int client = accept4(listener, nullptr, nullptr, SOCK_CLOEXEC);
    if (client < 0) continue;
    clients.emplace(client, std::async(std::launch::async, [this, client] {
      try {
        handle(client);
      } catch (const std::exception& e) {
        json_response(client, 500, {{"detail", e.what()}});
      }
      shutdown(client, SHUT_RDWR);
    }));
  }
  close(listener);
  for (auto& [client, task] : clients) shutdown(client, SHUT_RDWR);
  for (auto& [client, task] : clients) {
    task.wait();
    close(client);
  }
}

void Workbench::changed_response(int client, const Json& result) const {
  invalidate_display();
  json_response(client, 200, result);
}

void Workbench::proxy(int client, const Request& request, const std::string& task) const {
  if (task != "reference" && task != "retarget" && task != "planner" && task != "camera" &&
      task != "smpl" && task != "simulator")
    throw std::runtime_error("unsupported viewer");
  const auto owner = task == "reference" ? reference_source() : task;
  auto current = module(owner);
  if (!current.value("active", false) || !current.contains("viewer_proxy_url"))
    throw std::runtime_error("viewer task does not own its port");
  const auto port = viewer_port(owner);
  proxy_viewer(client, request, port, task);
}

void Workbench::static_file(int client, const std::string& raw) const {
  if (raw == "/") {
    const auto page = web_ / "index.html";
    if (!fs::is_regular_file(page)) {
      json_response(client, 503, {{"detail", "Build frontend with npm ci && npm run build"}});
      return;
    }
    response(client, 200, read_text(page), mime_type(page));
    return;
  }
  if (raw.rfind("/assets/", 0) != 0 || raw.find("..") != std::string::npos ||
      raw.find('%') != std::string::npos) {
    json_response(client, 404, {{"detail", "not found"}});
    return;
  }
  auto path = web_ / raw.substr(1);
  if (!within(path, web_) || !fs::is_regular_file(path)) {
    json_response(client, 404, {{"detail", "not found"}});
    return;
  }
  response(client, 200, read_text(path), mime_type(path));
}

void Workbench::handle(int client) {
  Request request;
  try {
    request = read_request(client);
  } catch (const std::exception& e) {
    json_response(client, 400, {{"detail", e.what()}});
    return;
  }
  const auto path = request.path.substr(0, request.path.find('?'));
  if (request.method != "GET" && request.method != "HEAD" && request.method != "POST") {
    json_response(client, 405, {{"detail", "method not allowed"}});
    return;
  }
  if ((request.method == "POST" || request.websocket) && request.headers.count("origin")) {
    auto origin = request.headers.at("origin"),
         host = request.headers.count("host") ? request.headers.at("host") : "";
    auto p = origin.find("://");
    if (p == std::string::npos || origin.substr(p + 3) != host) {
      json_response(client, 403, {{"detail", "cross-origin operation refused"}});
      return;
    }
  }
  try {
    if (path.rfind("/viewers/", 0) == 0) {
      auto tail = path.substr(9);
      auto slash = tail.find('/');
      auto task = tail.substr(0, slash);
      const auto subpath =
          slash == std::string::npos ? "/" : tail.substr(slash, tail.find('?', slash) - slash);
      if (request.method != "GET" && request.method != "HEAD" &&
          !(request.method == "POST" &&
            ((task == "simulator" && subpath == "/elastic") ||
             (task == "camera" && (subpath == "/preview/disconnect" || subpath == "/preview/resume")))))
        throw std::runtime_error("viewer request method unavailable");
      proxy(client, request, task);
      return;
    }
    if (path == "/api/language" && (request.method == "GET" || request.method == "POST")) {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto preference = state_ / "language.json";
      if (request.method == "POST") {
        const auto language = Json::parse(request.body).at("language").get<std::string>();
        if (language != "en" && language != "zh-CN")
          throw std::runtime_error("unsupported language");
        atomic_json(preference, {{"language", language}});
      }
      json_response(client, 200, read_json(preference, {{"language", nullptr}}));
      return;
    }
    if (path == "/api/status" && request.method == "GET") {
      json_response(client, 200, snapshot());
      return;
    }
    if (path == "/api/directories" && request.method == "GET") {
      auto params = query_params(request.path);
      json_response(client, 200, directories(params.count("path") ? params.at("path") : ""));
      return;
    }
    if (path == "/api/directories" && request.method == "POST") {
      auto body = Json::parse(request.body);
      auto name = body.value("name", "");
      if (!safe_session(name)) throw std::runtime_error("invalid directory name");
      auto parent = body.value("parent", "");
      auto listing = directories(parent);
      auto next = fs::path(listing.at("path").get<std::string>()) / name;
      if (fs::exists(next) || fs::is_symlink(next)) throw std::runtime_error("directory exists");
      fs::create_directory(next);
      changed_response(client, directories(next.string()));
      return;
    }
    if (path == "/api/conversion/profiles" && request.method == "GET") {
      const auto profiles = run_child_command(root_, {export_python().string(),
          (root_ / "scripts/collection/convert.py").string(), "--profiles"}, 10);
      json_response(client, 200, Json::parse(profiles));
      return;
    }
    if (path == "/api/collection/history" && request.method == "GET") {
      json_response(client, 200, collection_history(query_params(request.path).at("path")));
      return;
    }
    if (path == "/api/collection/config" && request.method == "POST") {
      changed_response(client, change_recording_preset(Json::parse(request.body)));
      return;
    }
    if (path == "/api/collection/validate" && request.method == "GET") {
      auto params = query_params(request.path);
      const auto profile = params.count("profile") ? params.at("profile") : (sim_target() ? "sim" : "full");
      const bool resume = params.count("resume") && params.at("resume") == "true";
      auto output = output_path(params.at("session"),
                                params.count("collections_dir") ? params.at("collections_dir") : "",
                                resume, collection_config(profile));
      Json result = {{"output", output.string()}};
      if (resume) result["saved_count"] = read_json(output / "collection.json").value("saved_count", 0);
      json_response(client, 200, result);
      return;
    }
    if (path.rfind("/api/logs/", 0) == 0 && request.method == "GET") {
      auto task = path.substr(10);
      if (task != "retarget" && task != "planner" && task != "camera" && task != "smpl" &&
          task != "collection" && task != "wbc" && task != "simulator" && task != "export")
        throw std::runtime_error("unknown task");
      const auto owner =
          (task == "retarget" || task == "planner") ? stored(task).value("runner_task", task) : task;
      json_response(client, 200, read_json(task_state_dir() / (owner + "-log.json"), Json::array()));
      return;
    }
    if (path == "/api/preflight" && request.method == "POST") {
      json_response(client, 200, preflight(request.body.empty() ? Json::object() : Json::parse(request.body)));
      return;
    }
    if (path == "/api/tasks/wbc/readiness" && request.method == "GET") {
      try {
        if (!module("wbc").value("active", false)) throw std::runtime_error("WBC is not running");
        preflight_topics(TopicCheck::Wbc, sim_target(), body_only(), input_source());
        json_response(client, 200, {{"ready", true}});
      } catch (const std::exception& e) {
        json_response(client, 200, {{"ready", false}, {"reason", e.what()}});
      }
      return;
    }
    if (path == "/api/tasks/retarget/readiness" && request.method == "GET") {
      try {
        preflight_topics(TopicCheck::Retarget, sim_target(), body_only(),
                         input_source(), input_capabilities(input_source()));
        json_response(client, 200, {{"ready", true}});
      } catch (const std::exception& e) {
        json_response(client, 200, {{"ready", false}, {"reason", e.what()}});
      }
      return;
    }
    if (path == "/api/collection/dependencies" && request.method == "GET") {
      try {
        preflight_topics(TopicCheck::BeforeCollection, sim_target(), body_only(),
                         recording_input(), Json::object(), recorder_profile_path());
        json_response(client, 200, {{"ready", true}});
      } catch (const std::exception& e) {
        json_response(client, 200, {{"ready", false}, {"reason", e.what()}});
      }
      return;
    }
    if (path == "/api/target" && request.method == "POST") {
      changed_response(client, change_target(Json::parse(request.body)));
      return;
    }
    if (path == "/api/reference/velocity" && request.method == "POST") {
      changed_response(client, drive_reference(Json::parse(request.body)));
      return;
    }
    if (path == "/api/wbc/velocity" && request.method == "POST") {
      changed_response(client, drive_wbc(Json::parse(request.body)));
      return;
    }
    if (path == "/api/wbc/mode" && request.method == "POST") {
      changed_response(client, change_wbc_mode(Json::parse(request.body)));
      return;
    }
    if (path == "/api/reference/vla/connection" && request.method == "GET") {
      json_response(client, 200, vla_connection());
      return;
    }
    if (path == "/api/reference/vla" && request.method == "POST") {
      changed_response(client, change_vla_settings(Json::parse(request.body)));
      return;
    }
    if (path == "/api/reference/reset" && request.method == "POST") {
      changed_response(client, reset_vla(Json::parse(request.body)));
      return;
    }
    if (path == "/api/reference/handover" && request.method == "POST") {
      changed_response(client, handover_reference(Json::parse(request.body)));
      return;
    }
    if (path == "/api/reference/config" && request.method == "POST") {
      changed_response(client, change_reference(Json::parse(request.body)));
      return;
    }
    if (path == "/api/input-source" && request.method == "POST") {
      changed_response(client, change_input_source(Json::parse(request.body)));
      return;
    }
    if (path == "/api/reference/control" && request.method == "POST") {
      changed_response(client, reference_control(Json::parse(request.body)));
      return;
    }
    if (path == "/api/retarget/config" && request.method == "POST") {
      changed_response(client, change_retarget_config(Json::parse(request.body)));
      return;
    }
    if (path == "/api/wbc/config" && request.method == "POST") {
      changed_response(client, change_wbc_config(Json::parse(request.body)));
      return;
    }
    if (path == "/api/simulator/reset" && request.method == "POST") {
      changed_response(client, reset_simulator(Json::parse(request.body)));
      return;
    }
    if (request.method == "POST" && path == "/api/episodes/verify") {
      json_response(client, 200, verify_episode(Json::parse(request.body)));
      return;
    }
    if (request.method == "POST" && path == "/api/episodes/delete-saved") {
      changed_response(client, delete_saved_episode(Json::parse(request.body)));
      return;
    }
    std::smatch match;
    if (request.method == "POST" &&
        std::regex_match(
            path, match,
            std::regex("/api/tasks/(retarget|planner|camera|smpl|collection|wbc|simulator|export)/"
                       "(start|stop)"))) {
      auto body = Json::parse(request.body);
      auto task = match[1].str(), operation = match[2].str();
      changed_response(client, operation == "start" ? start_task(task, body) : control(task, body, "stop"));
      return;
    }
    if (request.method == "POST" &&
        std::regex_match(path, match, std::regex("/api/episodes/(start|save|discard|stop)"))) {
      changed_response(client, control("collection", Json::parse(request.body), match[1].str()));
      return;
    }
    if (path.rfind("/api/", 0) == 0) {
      json_response(client, 404, {{"detail", "not found"}});
      return;
    }
    if (request.method == "GET" || request.method == "HEAD") {
      static_file(client, path);
      return;
    }
    json_response(client, 404, {{"detail", "not found"}});
  } catch (const std::exception& e) {
    if (request.method == "POST") invalidate_display();
    json_response(client, 409, {{"detail", e.what()}});
  }
}

}  // namespace wb
