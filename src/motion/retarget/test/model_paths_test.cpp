#include "retarget/model_paths.hpp"
#include <cassert>
#include <iostream>

int main() {
  retarget::Json config={{"backend","umr"},{"ik_model","${IK_MODEL}"},
    {"mjcf_path","${VIEWER_MODEL}"},{"hand_model","${HAND_MODEL}"},
    {"umr",{{"assets","${UMR_ASSETS}"},{"robot_model","${G1_MODEL}"}}}};
  unsetenv("ROBOT_RETARGET_UMR_ASSETS");
  setenv("ROBOT_RETARGET_CHECKPOINT_ROOT","/bench/checkpoints",1);
  auto local=config;retarget::resolve_model_paths(local);
  assert(local["umr"]["assets"]=="/bench/checkpoints/umr-g1-smplh/manifest.json");
  auto other=config;
  other["robot"]="lab_bot";
  bool refused=false;
  try {retarget::resolve_model_paths(other);}
  catch(const std::runtime_error& e){ refused=std::string(e.what()).find("UMR assets")!=std::string::npos; }
  assert(refused);
  setenv("ROBOT_RETARGET_UMR_ASSETS","/default/manifest.json",1);
  auto defaults=config;retarget::resolve_model_paths(defaults);
  assert(defaults["umr"]["assets"]=="/default/manifest.json");
  unsetenv("ROBOT_RETARGET_CHECKPOINT_ROOT");
  auto bare=config;
  retarget::resolve_model_paths(bare,false,"",std::string("none"));
  if (bare["umr"]["robot_model"]!=defaults["umr"]["robot_model"] ||
      bare["umr"]["robot_model"]==robot::description::assembly_layout("g1","none").simulation_model)
    throw std::runtime_error("The training model must not change when detaching hands");
  auto trained=config;
  trained["umr"]["robot_model"]="training.xml";
  retarget::resolve_model_paths(trained,false,"/demo/body.json",std::string("none"));
  if (trained["umr"]["robot_model"]!="/demo/training.xml")
    throw std::runtime_error("Explicit UMR training model was ignored");
  auto pinned=config;pinned["umr"]["assets"]="../../../../checkpoints/custom/manifest.json";
  retarget::resolve_model_paths(pinned,false,"/workspace/configs/robots/g1/retarget/custom.json");
  assert(pinned["umr"]["assets"]=="/workspace/checkpoints/custom/manifest.json");
  pinned["umr"]["assets"]="/explicit/manifest.json";
  retarget::resolve_model_paths(pinned,false,"/workspace/configs/robots/g1/retarget/custom.json");
  assert(pinned["umr"]["assets"]=="/explicit/manifest.json");
  unsetenv("ROBOT_RETARGET_UMR_ASSETS");
  retarget::resolve_model_paths(pinned);
  assert(pinned["umr"]["assets"]=="/explicit/manifest.json");
  bool rejected=false;
  try {retarget::resolve_model_paths(config);} catch(const std::runtime_error &) {rejected=true;}
  assert(rejected);
  // An external solver gets its own paths without a mandatory IK table,
  // Revo2 dependency or a hard-coded robot-specific model directory.
  retarget::Json external={{"robot","lab_bot"},{"backend","custom"},{"artifact","models/weights.bin"}};
  retarget::resolve_model_paths(external,false,"/demo/retarget.json");
  const auto& layout=robot::description::body_layout("lab_bot");
  assert(external["artifact"]=="/demo/models/weights.bin");
  assert(external["ik_model"]==layout.ik_model && external["mjcf_path"]==layout.ik_model);
  assert(external["viewer_track_body_names"][0]==layout.root_body);
  assert(!external.contains("hand_model"));
  std::cout<<"Pinned UMR assets survive launcher defaults and resolve relative to the config\n";
}
