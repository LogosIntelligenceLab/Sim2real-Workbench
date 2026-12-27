#include "reference/python_backend.hpp"
#include <robot_description/defaults.hpp>
#include <nlohmann/json.hpp>
#include <zmq.h>
#include <cmath>
#include <stdexcept>
namespace reference {
using Json=nlohmann::json;

// The wire format is versioned MessagePack with plain numeric arrays.
class PythonConnection final : public PythonBackend {
 public:
  explicit PythonConnection(const std::string& endpoint, uint64_t timeout_ns, const robot::description::BodyLayout& layout);
  ~PythonConnection() override;
  PythonConnection(const PythonConnection&)=delete;
  void poll(uint64_t now) override;
  bool ready() const override {return metadata_.has_value();}
  size_t history_frames() const override;
  uint64_t period_ns() const override;
  const std::string& status() const override {return status_;}
  bool inference_in_flight() const override {return busy_&&metadata_.has_value();}
  uint64_t inference_requests() const override {return inference_requests_;}
  void submit(const std::string& session, uint64_t epoch, uint64_t sequence,
              const std::vector<Record>& history, const std::string& instruction, uint64_t now) override;
  std::optional<Pose> sample(const std::string& session,uint64_t epoch,uint64_t now) override;
  void invalidate() override;
 private:
  bool send(const nlohmann::json&);
  void* context_=nullptr;void* socket_=nullptr;
  const robot::description::BodyLayout& layout_;
  uint64_t timeout_,sent_=0,next_id_=1,request_id_=0,retry_at_=0;
  bool busy_=false;
  uint64_t inference_requests_=0;
  std::string status_="connecting";
  std::optional<nlohmann::json> metadata_,request_;
  struct TimedPose { uint64_t time; Pose pose; };
  std::vector<TimedPose> future_;
  std::string session_;uint64_t epoch_=0;
};

std::unique_ptr<PythonBackend> make_python_backend(const std::string& endpoint, uint64_t timeout_ns, const robot::description::BodyLayout& layout) {
  return std::make_unique<PythonConnection>(endpoint, timeout_ns, layout);
}

PythonConnection::PythonConnection(const std::string& endpoint,uint64_t timeout,const robot::description::BodyLayout& layout):layout_(layout),timeout_(timeout) {
  context_=zmq_ctx_new();socket_=zmq_socket(context_,ZMQ_DEALER);
  int zero=0,one=1;zmq_setsockopt(socket_,ZMQ_LINGER,&zero,sizeof(zero));
  zmq_setsockopt(socket_,ZMQ_SNDHWM,&one,sizeof(one));zmq_setsockopt(socket_,ZMQ_RCVHWM,&one,sizeof(one));
  zmq_setsockopt(socket_,ZMQ_IMMEDIATE,&one,sizeof(one));
  if(zmq_connect(socket_,endpoint.c_str()))throw std::runtime_error("Cannot connect Python inference endpoint");
}
PythonConnection::~PythonConnection(){if(socket_)zmq_close(socket_);if(context_)zmq_ctx_term(context_);}
bool PythonConnection::send(const Json& message) {
  const auto bytes=Json::to_msgpack(message);
  return zmq_send(socket_,bytes.data(),bytes.size(),ZMQ_DONTWAIT)>=0;
}
size_t PythonConnection::history_frames() const {return metadata_?metadata_->at("history_frames").get<size_t>():0;}
uint64_t PythonConnection::period_ns() const {return metadata_?uint64_t(1e9/metadata_->at("fps").get<double>()):0;}
void PythonConnection::invalidate(){request_.reset();future_.clear();}
void PythonConnection::poll(uint64_t now) {
  zmq_msg_t message;zmq_msg_init(&message);
  const int received=zmq_msg_recv(&message,socket_,ZMQ_DONTWAIT);
  if(received>=0) {
    try {
      if(received>16*1024*1024)throw std::runtime_error("Oversized inference response");
      const auto* begin=static_cast<const uint8_t*>(zmq_msg_data(&message));
      const auto data=Json::from_msgpack(begin,begin+received);
      if(data.at("request_id").get<uint64_t>()==request_id_ && busy_) {
        busy_=false;
        if(data.at("protocol")!="sim2real_reference_v1"||!data.at("ok").get<bool>())throw std::runtime_error(data.value("error","Invalid inference protocol"));
        if(data.at("type")=="metadata") {
          const auto n=data.at("history_frames").get<int>();const auto fps=data.at("fps").get<double>();
          // Older G1 workers predate the identity fields. Other layouts must
          // positively identify both the body and the joint-order revision.
          const bool legacy=layout_.robot==robot::description::legacy_robot&&!data.contains("robot")&&!data.contains("asset");
          if(!legacy&&(data.at("robot")!=layout_.robot||data.at("asset")!=layout_.asset))
            throw std::runtime_error("Python backend robot or asset mismatch");
          if(n<1||n>4096||!std::isfinite(fps)||fps<1||fps>120||data.at("joint_names")!=Json(layout_.joints)||data.at("representation")!="xyz_wxyz_q"+std::to_string(layout_.joints.size()))throw std::runtime_error("Unsupported Python model contract");
          metadata_=data;status_="ready";
        } else if(request_ && data.at("session")==request_->at("session")&&data.at("epoch")==request_->at("epoch")&&data.at("based_on_sequence")==request_->at("based_on_sequence")) {
          auto rows=data.at("future").get<std::vector<std::vector<float>>>();
          if(rows.empty()||rows.size()>4096)throw std::runtime_error("Invalid inference horizon");
          std::vector<TimedPose> validated;
          const auto base=request_->at("cutoff_ns").get<uint64_t>();
          const auto dt=period_ns();
          for(size_t i=0;i<rows.size();++i) {
            const auto& row=rows[i];if(row.size()!=7+layout_.joints.size())throw std::runtime_error("Python prediction does not match registered layout");
            Pose p;p.q.resize(layout_.joints.size());std::copy_n(row.begin(),3,p.position.begin());std::copy_n(row.begin()+3,4,p.orientation.begin());std::copy_n(row.begin()+7,layout_.joints.size(),p.q.begin());validate(p);p.orientation=reference::normalize(p.orientation);
            validated.push_back({base+(i+1)*dt,p});
          }
          session_=request_->at("session").get<std::string>();epoch_=request_->at("epoch").get<uint64_t>();
          future_=std::move(validated);request_.reset();status_="ready";
        }
      }
    }catch(const std::exception& e){status_=e.what();request_.reset();future_.clear();retry_at_=now+1000000000;}
  }
  zmq_msg_close(&message);
  if(busy_&&now>=sent_&&now-sent_>timeout_) {busy_=false;request_.reset();future_.clear();metadata_.reset();status_="inference_timeout";retry_at_=now+1000000000;}
  if(!busy_&&!metadata_&&now>=retry_at_) {
    request_id_=next_id_++;
    if(send({{"protocol","sim2real_reference_v1"},{"type","metadata"},{"request_id",request_id_}})){busy_=true;sent_=now;}
  }
}
void PythonConnection::submit(const std::string& session,uint64_t epoch,uint64_t sequence,const std::vector<Record>& history,const std::string& instruction,uint64_t now) {
  if(busy_||!metadata_||history.size()!=history_frames()||now<retry_at_)return;
  // Prefetch while the tail is still available, rather than waiting for exhaustion.
  if(!future_.empty()&&future_.back().time>now+timeout_+2*period_ns())return;
  Json poses=Json::array();
  for(const auto& item:history){std::vector<float> row(item.frame.position.begin(),item.frame.position.end());row.insert(row.end(),item.frame.orientation.begin(),item.frame.orientation.end());row.insert(row.end(),item.frame.q.begin(),item.frame.q.end());poses.push_back(row);}
  request_id_=next_id_++;
  Json request={{"protocol","sim2real_reference_v1"},{"type","infer"},{"request_id",request_id_},{"session",session},{"epoch",epoch},{"based_on_sequence",sequence},{"cutoff_ns",history.back().time_ns},{"history",poses},{"instruction",instruction}};
  if(send(request)){request_=request;busy_=true;sent_=now;++inference_requests_;}
}
std::optional<Pose> PythonConnection::sample(const std::string& session,uint64_t epoch,uint64_t now) {
  if(session!=session_||epoch!=epoch_||future_.empty()||now>future_.back().time)return {};
  auto next=std::lower_bound(future_.begin(),future_.end(),now,[](const TimedPose& p,uint64_t t){return p.time<t;});
  if(next==future_.begin())return next->pose;
  auto before=next-1;
  return interpolate(before->pose,next->pose,double(now-before->time)/(next->time-before->time));
}
}
