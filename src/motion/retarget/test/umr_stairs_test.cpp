#include "retarget/retargeter.hpp"
#include "umr/solver.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)
using Json=nlohmann::json;

int main(int argc,char **argv) {
  if (argc!=2) return 1;
  const auto root=std::filesystem::path(argv[1]);
  const auto manifest=root/"checkpoints/umr-g1-smplh/manifest.json";
  if (!std::filesystem::is_regular_file(manifest)) return 77;
  Json config;
  std::ifstream(root/"configs/robots/g1/retarget/umr.json")>>config;
  config["umr"]["flat_ground_constraints"]=false;
  const auto model=(root/"src/core/description/models/g1/simulation/empty.xml").string();
  config["umr"]["assets"]=manifest.string();config["umr"]["robot_model"]=model;
  umr::Assets assets(manifest.string());umr::Smplh human(assets);
  umr::Rotations local;for (auto &r:local) r.setIdentity();
  local[0]=Eigen::Quaterniond(.5,.5,.5,.5).toRotationMatrix();
  local[16]=Eigen::AngleAxisd(-1.25,umr::Vec::UnitZ()).toRotationMatrix();
  local[17]=Eigen::AngleAxisd(1.25,umr::Vec::UnitZ()).toRotationMatrix();
  auto surface=human.pose(local,umr::Vec(.1,-.2,.95));
  constexpr int parents[22]={-1,0,0,0,1,2,3,4,5,6,7,8,9,9,9,12,13,14,16,17,18,19};
  std::array<Eigen::Quaterniond,22> global;
  retarget::InputBody standing;
  for (int i=0;i<22;++i) {
    global[i]=i?global[parents[i]]*Eigen::Quaterniond(local[i]):Eigen::Quaterniond(local[i]);
    const auto q=global[i]*Eigen::Quaterniond(0,0,1,0).conjugate();
    standing[i].quaternion_xyzw={q.x(),q.y(),q.z(),q.w()};
    for (int k=0;k<3;++k) standing[i].position[k]=1.15*surface.joints(i,k);
  }
  standing[22]=standing[20];standing[23]=standing[21];
  const double scale=assets.manifest.at("robot_height_m").get<double>()/
      assets.manifest.at("template_height_m").get<double>();
  // Native solver: all flat-plane objectives, anchors, linear constraints and
  // nonlinear lifting must disappear together. Test below the original floor.
  for (bool ground:{true,false}) {
    umr::Options options;options.flat_ground_constraints=ground;
    umr::Solver solver(model,assets,options);
    std::vector<double> seed={.1,-.2,.65,1.,0.,0.,0.};
    const auto defaults=config.at("default_joint_pos").get<std::vector<double>>();
    seed.insert(seed.end(),defaults.begin(),defaults.end());
    seed[10]+=.2;  // Deliberately unequal foot heights, as on adjacent steps.
    solver.set_pose(seed);
    umr::Surface target;
    target.points=solver.points();target.points.col(2).array()-=.25;
    target.normals=surface.normals;
    const auto problem=solver.linearize(target,false);
    if (!ground) CHECK(problem.inequalities.rows()==0);
    seed[2]-=.25;
    const auto pose=solver.solve(target,seed,true);
    if (ground) {
      CHECK(solver.last_anchor_count>0);
      CHECK(solver.floor_clearance()>-2e-6);
    } else {
      CHECK(solver.last_anchor_count==0);
      CHECK(solver.floor_clearance()<-.1);
      // A globally translated target has the same joint solution, even when
      // the two feet have different heights and cross the old floor.
      for (int j=0;j<3;++j) {
        const double dz=j==0?.35:(j==1?-.2:.0);
        auto shifted=target;shifted.points.col(2).array()+=dz;
        auto shifted_seed=seed;shifted_seed[2]+=dz;
        const auto moved=solver.solve(shifted,shifted_seed,true);
        for (int k=0;k<36;++k) CHECK(std::abs(moved[k]-pose[k]-(k==2?dz:0.))<1e-7);
      }
    }
  }
  // Exercise both the ordinary adapter and its optional independent baseline:
  // height restoration must not rely on support detection or the flat solver.
  for (bool baseline:{false,true}) {
    config["umr"]["preserve_base_pose"]=baseline;
    auto backend=retarget::make_retargeter(config);
    backend->set_height(1.8);
    retarget::InputFrame frame;frame.stream_id="stairs";frame.body=standing;
    retarget::Output initial,last;
    double total_scale=0;
    for (int i=0;i<140;++i) {
      const double dz=i<40?0.:(i<80?std::min(.3,(i-39)*.015):std::max(-.2,.3-(i-79)*.015));
      frame.body=standing;for (auto &joint:frame.body) joint.position[2]+=dz;
      frame.sample_time_ns=frame.body_time_ns=1000000000+uint64_t(i)*20000000;
      last=backend->solve(frame);
      const auto metadata=backend->metadata();
      total_scale=metadata.at("source_leg_scale").get<double>()*scale;
      CHECK(metadata.at("flat_ground_constraints")==false);
      if (i==39) initial=last;
      if (i>=40) {
        CHECK(std::abs(last.qpos[2]-initial.qpos[2]-dz*total_scale)<.003);
        CHECK(std::abs(last.viewer_body[0].position[2]-initial.viewer_body[0].position[2]-dz*total_scale)<1e-9);
      }
    }

  }
  std::cout<<"UMR stairs disables flat contact, anchors, inequalities and root lifting; preserves scaled ascent/descent and independent baseline\n";
}
