#include "wbc/core.hpp"
#include <cassert>
struct TestPolicy:wbc::Policy {
 wbc::Joints defaults=wbc::Joints(24),p=wbc::Joints(24),d=wbc::Joints(24);
 TestPolicy(){defaults.fill(.2);p.fill(20);d.fill(2);}
 const wbc::Joints& default_position()const override{return defaults;}
 const wbc::Joints& kp()const override{return p;}
 const wbc::Joints& kd()const override{return d;}
 void enter(const wbc::RobotState&)override{}
 std::optional<wbc::Command> step(const wbc::RobotState&,const wbc::Axes&)override {wbc::Command c;c.dq_target.resize(24);c.tau_ff.resize(24);c.q_target=defaults;c.kp=p;c.kd=d;return c;}
 std::optional<wbc::RootOrientation> safety_orientation()const override{return wbc::RootOrientation{1,0,0,0};}
};
struct IO:wbc::RobotIO {
 wbc::Command last;int writes=0;
 std::optional<wbc::RobotState> read_state()override {wbc::RobotState s;s.joint_pos.resize(24);s.joint_vel.resize(24);return s;}
 void write_command(const wbc::Command& c)override {last=c;++writes;for(const auto* v:{&c.q_target,&c.dq_target,&c.tau_ff,&c.kp,&c.kd})assert(v->size()==24);}
};
int main(int argc,char** argv) {
 assert(argc==2);auto config=wbc::load_config(argv[1]);
 assert(config.policies.at(config.reference_policy).motion_ros_asset=="lab_body");
 TestPolicy policy;IO io;
 wbc::Core core(config,io,{{"mimiclite",&policy}});core.step({});assert(io.writes==1&&!io.last.active_control);
 core.step("fixstand");for(int i=0;i<105;++i)core.step({});assert(core.stand_complete()&&io.last.active_control);
 core.step("mimiclite");assert(core.state_name()=="mimiclite"&&io.last.q_target.size()==24&&io.last.q_target[0]==.2f);
 assert(io.last.active_control);core.step("passive");assert(!io.last.active_control);
 const int writes=io.writes;
 policy.defaults.resize(1);
 try {core.step("fixstand");assert(false);} catch(const std::invalid_argument&) {}
 assert(io.writes==writes);
 bool rejected=false;try{wbc::load_config(argv[1],"g1_29dof");}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
}
