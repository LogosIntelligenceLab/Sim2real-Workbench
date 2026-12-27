#pragma once
#include <sys/socket.h>
#include <poll.h>
#include <chrono>
#include <cerrno>
#include <cstdint>

namespace video {
// SO_SNDTIMEO does not bound a whole packet across partial writes.
inline bool send_until(int fd,const uint8_t* bytes,size_t size,
                       std::chrono::steady_clock::time_point deadline) {
  size_t done=0;
  while(done<size) {
    const auto now=std::chrono::steady_clock::now();
    if(now>=deadline) return false;
    const auto count=send(fd,bytes+done,size-done,MSG_NOSIGNAL|MSG_DONTWAIT);
    if(count>0) {done+=size_t(count);continue;}
    if(count==0) return false;
    if(errno==EINTR) continue;
    if(errno!=EAGAIN&&errno!=EWOULDBLOCK) return false;
    pollfd pending{fd,POLLOUT,0};
    const auto remaining=std::chrono::duration_cast<std::chrono::milliseconds>(deadline-now).count();
    const auto ready=poll(&pending,1,int(remaining+1));
    if(ready<0&&errno==EINTR) continue;
    if(ready<=0||(pending.revents&(POLLERR|POLLHUP|POLLNVAL))) return false;
  }
  return std::chrono::steady_clock::now()<=deadline;
}
}
