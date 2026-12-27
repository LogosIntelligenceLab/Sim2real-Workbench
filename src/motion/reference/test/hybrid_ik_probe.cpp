#include "retarget/hybrid_ik.hpp"
#include "retarget/model_paths.hpp"
#include "retarget/core.hpp"
#include <fstream>
#include <iostream>
#include <chrono>
using Json=nlohmann::json;
int main(int argc,char** argv){
 try {
  if(argc!=2)throw std::invalid_argument("hybrid_ik_probe RETARGET_CONFIG");
  Json config;std::ifstream(argv[1])>>config;retarget::resolve_model_paths(config,false,argv[1]);
  auto backend=retarget::make_retargeter(config);backend->set_height(1.7);
  retarget::HybridIk solver(config,Json::object());
  std::string line;
  while(std::getline(std::cin,line)){
   try{
    const auto request=Json::parse(line);retarget::InputFrame input;input.stream_id="probe";
    input.sample_time_ns=request.at("now");input.reset=request.value("reset",false);
    const auto body=retarget::parse_body(request.at("body"));
    for(size_t i=0;i<body.size();++i){for(int j=0;j<3;++j)input.body[i].position[j]=body[i].p[j];const auto& q=body[i].q;input.body[i].quaternion_xyzw={q.x(),q.y(),q.z(),q.w()};}
    const auto start=std::chrono::steady_clock::now();
    auto human=backend->solve(input,true);
    const auto solve_start=std::chrono::steady_clock::now();
    const auto result=solver.solve(request.at("planner").get<std::vector<double>>(),request.at("published").get<std::vector<double>>(),human.human_targets.get(),request.at("epoch"),request.at("now"),request.value("hip_bend",0.));
    const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    std::cout<<Json{{"qpos",result.qpos},{"hip_bend",result.hip_bend},{"hip_pivot",result.hip_pivot},{"foot_position_error",result.foot_position_error},{"foot_rotation_error",result.foot_rotation_error},{"floor_clearance",result.floor_clearance},{"weight",result.weight},{"root_position_error",result.root_position_error},{"root_rotation_error",result.root_rotation_error},{"leg_joint_error",result.leg_joint_error},{"ms",ms},{"human_ms",std::chrono::duration<double,std::milli>(solve_start-start).count()},{"solve_ms",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-solve_start).count()}}.dump()<<std::endl;
   }catch(const std::exception& e){std::cout<<Json{{"error",e.what()}}.dump()<<std::endl;}
  }
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
