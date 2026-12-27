#include "video/protocol.hpp"
#include <cassert>
#include <iostream>
int main() {
  std::vector<uint8_t> jpeg={0xff,0xd8,0xff,0xc0,0,11,8,0,32,0,64,3,1,0,0,0xff,0xd9};
  auto size=video::jpeg_size(jpeg);assert(size.width==64&&size.height==32);
  auto wire=video::packet(video::frame,jpeg);
  assert(wire.size()==jpeg.size()+5&&wire[0]==2&&wire[4]==jpeg.size());
  assert(std::equal(jpeg.begin(),jpeg.end(),wire.begin()+5));
  jpeg.back()=0;bool rejected=false;try {video::jpeg_size(jpeg);}catch(const std::invalid_argument&) {rejected=true;}
  assert(rejected);std::cout<<"JPEG metadata and unchanged protocol 2 payload passed\n";
}
