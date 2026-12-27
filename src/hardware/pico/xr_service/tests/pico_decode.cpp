#include "pico/decoder.hpp"
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <iostream>
#include <iomanip>
template<class T> std::string wire(const T& m) {
  rclcpp::Serialization<T> serializer;rclcpp::SerializedMessage message;serializer.serialize_message(&m,&message);
  const auto& data=message.get_rcl_serialized_message();std::ostringstream out;
  for(size_t i=0;i<data.buffer_length;++i) out<<std::hex<<std::setfill('0')<<std::setw(2)<<unsigned(data.buffer[i]);
  return out.str();
}
int main() {
  pico::Decoder decoder;std::string line;uint64_t seq=0;
  while(std::getline(std::cin,line)) {
    pico::Json out;
    try {
      auto m=decoder.decode({"transport","device",line,seq++,1000,2000,0},3000);
      if(m.body) { m.body->stream_id="normalized";out["body"]=wire(*m.body); }
      m.controllers.stream_id=m.headset.stream_id=m.hands.stream_id=m.trackers.stream_id="normalized";
      out["controllers"]=wire(m.controllers);out["headset"]=wire(m.headset);out["hands"]=wire(m.hands);out["trackers"]=wire(m.trackers);
    } catch(const std::exception&) {out={{"error",true}};}
    std::cout<<out.dump()<<std::endl;
  }
}
