#pragma once
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace video {
inline constexpr uint32_t max_packet=16*1024*1024;
enum Kind : uint8_t {config=1,frame=2,status=3};
struct Size {uint16_t width=0,height=0;};
inline Size jpeg_size(const std::vector<uint8_t>& data) {
  if(data.size()<4||data.size()>max_packet||data[0]!=0xff||data[1]!=0xd8||data[data.size()-2]!=0xff||data.back()!=0xd9)
    throw std::invalid_argument("expected complete JPEG");
  for(size_t offset=2;offset<data.size()-2;) {
    if(data[offset++]!=0xff) throw std::invalid_argument("invalid JPEG marker");
    while(offset<data.size()&&data[offset]==0xff) ++offset;
    if(offset>=data.size()) break;
    uint8_t marker=data[offset++];
    if(marker==0xda||marker==0xd9) break;
    if(marker==0x01||(marker>=0xd0&&marker<=0xd7)) continue;
    if(offset+2>data.size()) break;
    size_t length=(size_t(data[offset])<<8)|data[offset+1];
    if(length<2||offset+length>data.size()) throw std::invalid_argument("invalid JPEG segment length");
    if((marker>=0xc0&&marker<=0xc3)||(marker>=0xc5&&marker<=0xc7)||(marker>=0xc9&&marker<=0xcb)||(marker>=0xcd&&marker<=0xcf)) {
      if(length<8) throw std::invalid_argument("invalid JPEG SOF");
      Size result{uint16_t((data[offset+5]<<8)|data[offset+6]),uint16_t((data[offset+3]<<8)|data[offset+4])};
      if(result.width<16||result.width>4096||result.height<16||result.height>4096)
        throw std::invalid_argument("unsupported JPEG dimensions");
      return result;
    }
    offset+=length;
  }
  throw std::invalid_argument("JPEG has no supported SOF");
}
inline std::vector<uint8_t> packet(uint8_t kind,const std::vector<uint8_t>& data) {
  if(kind<1||kind>3||data.empty()||data.size()>max_packet) throw std::invalid_argument("invalid video packet");
  uint32_t n=data.size();std::vector<uint8_t> out{kind,uint8_t(n>>24),uint8_t(n>>16),uint8_t(n>>8),uint8_t(n)};
  out.insert(out.end(),data.begin(),data.end());return out;
}
inline std::vector<uint8_t> packet(uint8_t kind,const std::string& text) {
  return packet(kind,std::vector<uint8_t>(text.begin(),text.end()));
}
}
