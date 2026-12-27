#pragma once
#include <chrono>
#include <fstream>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <unistd.h>
#include <builtin_interfaces/msg/time.hpp>
namespace peripheral {
class FileLock {
  int fd_=-1;
 public:
  explicit FileLock(const std::string& name) {
    std::string runtime=getenv("XDG_RUNTIME_DIR")?getenv("XDG_RUNTIME_DIR"):"/run/user/"+std::to_string(getuid());
    fd_=open((runtime+"/"+name+".lock").c_str(),O_CREAT|O_RDWR|O_CLOEXEC,0600);
    if(fd_<0) throw std::runtime_error("cannot open process lock");
    if(flock(fd_,LOCK_EX|LOCK_NB)) {close(fd_);fd_=-1;throw std::runtime_error("service already running");}
  }
  FileLock(const FileLock&)=delete;
  FileLock& operator=(const FileLock&)=delete;
  ~FileLock() {if(fd_>=0) close(fd_);}
};
inline uint64_t wall_ns() { return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count(); }
inline uint64_t mono_ns() { return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
inline double mono_s() { return mono_ns()*1e-9; }
inline builtin_interfaces::msg::Time stamp(uint64_t ns) {
  builtin_interfaces::msg::Time t; t.sec=ns/1000000000; t.nanosec=ns%1000000000; return t;
}
inline int64_t ns(const builtin_interfaces::msg::Time& t) { return int64_t(t.sec)*1000000000+t.nanosec; }
inline std::string uuid() {
  std::ifstream f("/proc/sys/kernel/random/uuid"); std::string s; std::getline(f,s);
  if(s.empty()) throw std::runtime_error("cannot generate stream UUID");
  return s;
}
}
