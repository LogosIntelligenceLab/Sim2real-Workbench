#include "pico/diagnostics.hpp"
#include <iostream>
#include <stdexcept>

static void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

int main() {
  try {
    pico::ReceiveDiagnostics d;
    auto a=d.received("one","device",1000000000,1001000000,0);
    d.completed(a,5000000000,true,1001000000,1002000000);
    require(a.new_stream && !a.spike(),"first sample must not be a timing gap");
    auto b=d.received("one","device",1011000000,1012000000,0);
    d.completed(b,5011000000,true,1012000000,1013000000);
    require(!b.spike() && b.rx_gap_ms==11 && b.sdk_gap_ms==11,"normal independent clocks");
    auto network=d.received("one","device",1211000000,1212000000,0);
    d.completed(network,5022000000,true,1212000000,1213000000);
    require(network.spike() && network.rx_gap_ms==200 && network.sdk_gap_ms==11,
            "receive stall must remain distinguishable from SDK production");
    auto sender=d.received("one","device",1222000000,1223000000,0);
    d.completed(sender,5222000000,true,1223000000,1224000000);
    require(sender.spike() && sender.rx_gap_ms==11 && sender.sdk_gap_ms==200,"sender stall");
    auto queue=d.received("one","device",1233000000,1293000000,7);
    d.completed(queue,5233000000,true,1293000000,1363000000);
    require(queue.queue_ms==60 && queue.work_ms==70 && queue.spike(),"queue and processing stalls");
    auto reset=d.received("one","device",1374000000,1375000000,7);
    d.completed(reset,1000000,true,1375000000,1376000000);
    require(reset.sdk_reset && reset.sdk_gap_ms==0,"SDK clock reset is not an enormous interval");
    auto reconnect=d.received("two","device",2000000000,2001000000,7);
    d.completed(reconnect,2000000,false,2001000000,2002000000);
    require(reconnect.new_stream && !reconnect.spike(),"reconnect must reset timing baselines");
    auto report=d.report(6001000000);
    require(report.find("dropped_total=7")!=std::string::npos,"queue loss preserved");
    require(report.find("sdk_reset=1")!=std::string::npos,"clock reset preserved");
    require(d.idle_ms(2300000000)==300,"idle detection uses host receive time");
    require(!d.report_due(6002000000),"report starts a fresh window");
    auto next=d.received("two","device",6011000000,6012000000,7);
    d.completed(next,3000000,false,6012000000,6013000000);
    require(next.rx_gap_ms==4011,"periodic summary must preserve inter-packet baseline");
    std::cout << "PICO timing: independent clocks, receive/sender/queue/work stalls, reconnect, idle and summary baselines passed\n";
    return 0;
  } catch(const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
