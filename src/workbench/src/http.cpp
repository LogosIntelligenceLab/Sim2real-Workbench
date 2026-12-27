#include "http.hpp"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <cctype>
#include <sstream>

namespace wb {

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
  return s;
}
Request read_request(int fd) {
  timeval timeout{10, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  std::string raw;
  char buf[4096];
  size_t end;
  while ((end = raw.find("\r\n\r\n")) == std::string::npos) {
    if (raw.size() > 65536) throw std::runtime_error("HTTP header too large");
    auto n = recv(fd, buf, sizeof(buf), 0);
    if (n <= 0) throw std::runtime_error("HTTP connection closed");
    raw.append(buf, n);
  }
  Request r;
  std::istringstream head(raw.substr(0, end));
  head >> r.method >> r.path >> r.version;
  std::string line;
  std::getline(head, line);
  while (std::getline(head, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const auto p = line.find(':');
    if (p == std::string::npos) continue;
    auto value = line.substr(p + 1);
    value.erase(0, value.find_first_not_of(' '));
    r.headers[lower(line.substr(0, p))] = value;
  }
  size_t length = 0;
  if (r.headers.count("content-length")) length = std::stoul(r.headers.at("content-length"));
  if (length > 1024 * 1024) throw std::runtime_error("HTTP body too large");
  r.body = raw.substr(end + 4);
  while (r.body.size() < length) {
    auto n = recv(fd, buf, std::min(sizeof(buf), length - r.body.size()), 0);
    if (n <= 0) throw std::runtime_error("incomplete HTTP body");
    r.body.append(buf, n);
  }
  r.websocket = lower(r.headers.count("upgrade") ? r.headers.at("upgrade") : "") == "websocket";
  return r;
}
void response(int fd, int code, const std::string& body, const std::string& mime) {
  const std::map<int, std::string> names{{200, "OK"},
                                         {201, "Created"},
                                         {400, "Bad Request"},
                                         {403, "Forbidden"},
                                         {404, "Not Found"},
                                         {405, "Method Not Allowed"},
                                         {409, "Conflict"},
                                         {413, "Payload Too Large"},
                                         {500, "Internal Server Error"},
                                         {501, "Not Implemented"},
                                         {502, "Bad Gateway"},
                                         {503, "Unavailable"}};
  auto head = "HTTP/1.1 " + std::to_string(code) + " " + names.at(code) + "\r\nContent-Type: " + mime +
              "\r\nContent-Length: " + std::to_string(body.size()) +
              "\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\n\r\n";
  send_all(fd, head);
  send_all(fd, body);
}
void json_response(int fd, int code, const Json& body) {
  response(fd, code, body.dump());
}
std::string decode_url(const std::string& s) {
  std::string out;
  for (size_t i = 0; i < s.size(); ++i) {
    if (s[i] == '%' && i + 2 < s.size()) {
      int hi = std::isxdigit(s[i + 1]) ? std::stoi(s.substr(i + 1, 1), nullptr, 16) : -1;
      int lo = std::isxdigit(s[i + 2]) ? std::stoi(s.substr(i + 2, 1), nullptr, 16) : -1;
      if (hi >= 0 && lo >= 0) {
        out += char(hi * 16 + lo);
        i += 2;
        continue;
      }
    }
    out += s[i] == '+' ? ' ' : s[i];
  }
  return out;
}
std::map<std::string, std::string> query_params(const std::string& path) {
  std::map<std::string, std::string> result;
  const auto q = path.find('?');
  if (q == std::string::npos) return result;
  std::istringstream input(path.substr(q + 1));
  std::string part;
  while (std::getline(input, part, '&')) {
    auto e = part.find('=');
    result[decode_url(part.substr(0, e))] = e == std::string::npos ? "" : decode_url(part.substr(e + 1));
  }
  return result;
}
std::string mime_type(const fs::path& path) {
  const auto ext = path.extension().string();
  if (ext == ".html") return "text/html; charset=utf-8";
  if (ext == ".js") return "text/javascript; charset=utf-8";
  if (ext == ".css") return "text/css; charset=utf-8";
  if (ext == ".svg") return "image/svg+xml";
  if (ext == ".png") return "image/png";
  return "application/octet-stream";
}
int tcp_listener(const std::string& host, int port) {
  int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) throw std::runtime_error(err("socket"));
  int yes = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  if (inet_pton(AF_INET, host.c_str(), &a.sin_addr) != 1) throw std::runtime_error("invalid IPv4 host");
  if (bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) || listen(fd, 64))
    throw std::runtime_error(err("bind/listen"));
  return fd;
}
int tcp_connect(int port) {
  int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) throw std::runtime_error(err("socket"));
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
  if (connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a))) {
    close(fd);
    throw std::runtime_error(err("viewer connection"));
  }
  return fd;
}

}  // namespace wb
