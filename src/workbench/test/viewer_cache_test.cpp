// Exercise ownership changes on ephemeral loopback ports, never robot I/O.
#include <arpa/inet.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <atomic>
#include <csignal>
#include <iostream>
#include <thread>
#include "../src/http.hpp"
#include "../src/viewer.hpp"

void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
int main() {
  using namespace wb;
  int command[2], reply[2];
  if (pipe(command) || pipe(reply)) return 1;
  const pid_t child = fork();
  if (child < 0) return 1;
  if (child == 0) {
    prctl(PR_SET_PDEATHSIG, SIGTERM);
    close(command[1]);
    close(reply[0]);
    int listener = tcp_listener("127.0.0.1", 0);
    sockaddr_in address{};
    socklen_t size = sizeof(address);
    getsockname(listener, reinterpret_cast<sockaddr*>(&address), &size);
    const int port = ntohs(address.sin_port);
    if (write(reply[1], &port, sizeof(port)) != sizeof(port)) _exit(1);
    char action;
    while (read(command[0], &action, 1) == 1) {
      if (action == 'c') {
        close(listener);
        listener = -1;
      } else if (action == 'o')
        listener = tcp_listener("127.0.0.1", port);
      if (write(reply[1], &action, 1) != 1) _exit(1);
    }
    _exit(0);
  }
  close(command[0]);
  close(reply[1]);
  int result = 0;
  try {
    int port = 0;
    require(read(reply[0], &port, sizeof(port)) == sizeof(port), "child listener startup failed");
    ViewerOwnershipCache cache;
    require(cache.owned(child, port), "listener owner not recognized");
    require(cache.owned(child, port), "cached listener not recognized");
    require(cache.owned(getpid(), port), "descendant listener not recognized");
    require(cache.owned(child, port), "switching owner reused the wrong cache entry");
    const auto send_action = [&](char action) {
      require(write(command[1], &action, 1) == 1, "child command failed");
      char ack = 0;
      require(read(reply[0], &ack, 1) == 1 && ack == action, "child acknowledgement failed");
    };
    send_action('c');
    int replacement = tcp_listener("127.0.0.1", port);
    const bool wrongly_owned = cache.owned(child, port);
    close(replacement);
    require(!wrongly_owned, "cached child ownership accepted a port rebound by its parent");
    send_action('o');
    require(cache.owned(child, port), "restarted listener not discovered");
    std::atomic<bool> valid{true};
    std::vector<std::thread> clients;
    for (int i = 0; i < 4; ++i)
      clients.emplace_back([&] {
        for (int j = 0; j < 10; ++j)
          if (!cache.owned(child, port)) valid = false;
      });
    for (auto& client : clients) client.join();
    require(valid, "concurrent ownership checks disagreed");
    kill(child, SIGTERM);
    waitpid(child, nullptr, 0);
    require(!cache.owned(child, port), "cached ownership survived process exit");
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    kill(child, SIGTERM);
    waitpid(child, nullptr, 0);
    result = 1;
  }
  close(command[1]);
  close(reply[0]);
  return result;
}
