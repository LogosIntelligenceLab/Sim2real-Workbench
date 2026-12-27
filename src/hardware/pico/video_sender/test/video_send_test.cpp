#include "video/send.hpp"
#include <unistd.h>
#include <atomic>
#include <iostream>
#include <thread>
#include <vector>

int main() {
  int sockets[2];
  if(socketpair(AF_UNIX,SOCK_STREAM,0,sockets)) return 1;
  int buffer=8192;
  setsockopt(sockets[0],SOL_SOCKET,SO_SNDBUF,&buffer,sizeof(buffer));
  std::atomic<size_t> received{0};
  std::thread reader([&] {
    uint8_t bytes[4096];
    for(;;) {
      auto count=recv(sockets[1],bytes,sizeof(bytes),0);
      if(count<=0) break;
      received+=size_t(count);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  std::vector<uint8_t> bytes(256*1024,42);
  auto start=std::chrono::steady_clock::now();
  const bool sent=video::send_until(sockets[0],bytes.data(),bytes.size(),start+std::chrono::milliseconds(150));
  const auto elapsed=std::chrono::steady_clock::now()-start;
  shutdown(sockets[0],SHUT_WR);reader.join();
  close(sockets[0]);close(sockets[1]);
  if(sent||received==0||received>=bytes.size()||elapsed<std::chrono::milliseconds(100)||
     elapsed>std::chrono::milliseconds(500)) {
    std::cerr<<"Slow receiver did not enforce the whole-packet deadline\n";return 1;
  }
  if(socketpair(AF_UNIX,SOCK_STREAM,0,sockets)) return 1;
  bytes.resize(32);
  const bool expired=video::send_until(sockets[0],bytes.data(),bytes.size(),std::chrono::steady_clock::now());
  const bool complete=video::send_until(sockets[0],bytes.data(),bytes.size(),std::chrono::steady_clock::now()+std::chrono::seconds(1));
  std::vector<uint8_t> wire(bytes.size());
  const auto count=recv(sockets[1],wire.data(),wire.size(),0);
  close(sockets[1]);
  const bool closed=video::send_until(sockets[0],bytes.data(),bytes.size(),std::chrono::steady_clock::now()+std::chrono::seconds(1));
  close(sockets[0]);
  if(expired||!complete||count!=ssize_t(bytes.size())||wire!=bytes||closed) return 1;
  std::cout<<"Partial progress cannot extend the send deadline; expired and closed sockets rejected\n";
}
