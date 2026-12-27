#pragma once

#include <map>
#include "runtime.hpp"

namespace wb {

struct Request {
  std::string method, path, version, body;
  std::map<std::string, std::string> headers;
  bool websocket = false;
};

Request read_request(int fd);
void response(int fd, int code, const std::string& body, const std::string& mime = "application/json");
void json_response(int fd, int code, const Json& body);
std::string decode_url(const std::string& s);
std::map<std::string, std::string> query_params(const std::string& path);
std::string mime_type(const fs::path& path);
int tcp_listener(const std::string& host, int port);
int tcp_connect(int port);

}  // namespace wb
