#pragma once

#include "wbc/core.hpp"
#include "wbc/keyboard_velocity.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <nlohmann/json.hpp>
#include <chrono>
#include <algorithm>
#include <deque>
#include <mutex>

namespace wbc {
// ROS callbacks only queue requests. Core state changes remain on the control thread.
class ModeControl {
 public:
  using Json=nlohmann::json;
  struct Request {std::string id,stream,target,expected;uint64_t expires;};
  static uint64_t wall_ns(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();}
  ModeControl(rclcpp::Node::SharedPtr node,std::string prefix,std::string stream,
              std::map<std::string,StateConfig> states)
      :stream_(std::move(stream)),states_(std::move(states)){
    if(!prefix.empty()&&prefix[0]!='/')prefix="/"+prefix;
    publisher_=node->create_publisher<std_msgs::msg::String>(prefix+"/control/mode_status",rclcpp::QoS(1).reliable());
    subscriber_=node->create_subscription<std_msgs::msg::String>(prefix+"/control/command",rclcpp::QoS(1).reliable(),
      [this,node](std_msgs::msg::String::ConstSharedPtr message){
        try{
          const auto j=Json::parse(message->data);
          if(j.value("kind","")=="velocity"){
            std::lock_guard<std::mutex> lock(mutex_);
            const auto now=wall_ns(),expires=j.at("expires_ns").get<uint64_t>();
            if(j.at("stream_id")!=stream_||status_.value("state","")!="velocity"||
               expires<=now||expires-now>300000000ULL)return;
            keyboard_.accept(j.at("sequence").get<uint64_t>(),j.at("forward").get<int>(),
                             j.at("left").get<int>(),j.value("yaw",0),std::chrono::steady_clock::now());
            return;
          }
          Request r{j.at("request_id").get<std::string>(),j.at("stream_id").get<std::string>(),j.at("state").get<std::string>(),j.at("expected_state").get<std::string>(),j.at("expires_ns").get<uint64_t>()};
          if(r.id.empty()||r.id.size()>128)throw std::invalid_argument("Invalid mode request ID");
          std::lock_guard<std::mutex> lock(mutex_);
          if(std::find(seen_.begin(),seen_.end(),r.id)!=seen_.end())return;
          seen_.push_back(r.id);if(seen_.size()>64)seen_.pop_front();
          const auto now=wall_ns();
          if(r.stream!=stream_){reply(r,false,"WBC 实例已变化，请刷新");return;}
          if(r.expires<now||r.expires-now>1000000000ULL){reply(r,false,"模式请求已过期");return;}
          if(!states_.count(r.target)){reply(r,false,"未知 WBC 状态");return;}
          // Keep a bounded mailbox; a Passive request supersedes a queued activation.
          if(pending_&&r.target!="passive"){reply(r,false,"另一个模式请求正在处理");return;}
          pending_=std::move(r);
        }catch(const std::exception& e){RCLCPP_WARN(node->get_logger(),"Rejected WBC web command: %s",e.what());}
      });
    timer_=node->create_wall_timer(std::chrono::milliseconds(100),[this]{
      Json snapshot;
      {std::lock_guard<std::mutex> lock(mutex_);snapshot=status_;snapshot["result"]=result_;}
      if(snapshot.empty()||!snapshot.contains("state"))return;
      std_msgs::msg::String m;m.data=snapshot.dump();publisher_->publish(m);
    });
  }
  std::optional<Request> take(const std::string& current){
    std::lock_guard<std::mutex> lock(mutex_);
    auto request=std::move(pending_);pending_.reset();if(!request)return {};
    const auto& r=*request;const auto now=wall_ns();
    if(r.stream!=stream_){reply(r,false,"WBC 实例已变化，请刷新");return {};}
    if(r.expires<now||r.expires-now>1000000000ULL){reply(r,false,"模式请求已过期");return {};}
    if(!states_.count(r.target)){reply(r,false,"未知 WBC 状态");return {};}
    if(r.target!="passive"&&r.expected!=current){reply(r,false,"WBC 状态已变化，请刷新");return {};}
    return request;
  }
  Axes velocity_axes(const std::string& state,const Axes& pico,bool changing){
    std::lock_guard<std::mutex> lock(mutex_);
    return keyboard_.axes(state=="velocity"&&!changing,pico,std::chrono::steady_clock::now());
  }
  void update(const Core& core,const std::optional<Request>& request={},bool applied=false){
    std::lock_guard<std::mutex> lock(mutex_);
    Json allowed=Json::array(),names=Json::array();const auto current=core.state_name();
    for(const auto& item:states_)names.push_back(item.first);
    if(current!="passive")allowed.push_back("passive");
    if(current!="fixstand"||core.stand_complete())for(const auto& item:states_.at(current).transitions)
      if(item.first!="passive"&&item.first!=current)allowed.push_back(item.first);
    status_={{"keyboard_velocity",true},{"protocol","sim2real_wbc_mode_v1"},{"stream_id",stream_},{"state",current},
             {"stand_complete",core.stand_complete()},{"control_step",core.control_step()},
             {"safety_latched",core.safety_status().latched},{"safety_reason",core.safety_status().reason},
             {"orientation_error_rad",core.safety_status().orientation_error_rad},
             {"states",names},{"allowed",allowed}};
    if(request)reply(*request,applied,applied?"":core.safety_status().latched?
      "已进入保护阻尼：可重新请求 FixStand；切换未执行时请检查机器人状态是否可用":
      "切换未执行：请检查状态顺序、站立过渡、机器人状态和策略参考；同时收到 PICO 请求时优先处理 PICO（Passive 优先）");
  }
 private:
  void reply(const Request& r,bool ok,const std::string& error){result_={{"request_id",r.id},{"ok",ok},{"error",error}};}
  std::string stream_;std::map<std::string,StateConfig> states_;
  std::mutex mutex_;std::optional<Request> pending_;std::deque<std::string> seen_;
  KeyboardVelocity keyboard_;
  Json status_=Json::object(),result_=Json::object();
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscriber_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
