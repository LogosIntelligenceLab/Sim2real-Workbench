#include "simulator/core.hpp"
#include <cassert>
#include <cmath>

void check(const char* path,bool with_hands) {
  simulator::Core sim(path,with_hands);
  auto* model=const_cast<mjModel*>(sim.model());
  auto* data=const_cast<mjData*>(sim.data());
  assert(model->opt.integrator==mjINT_IMPLICITFAST);
  // Runtime PD must leave every joint's shared asset inertia and torque limit intact.
  char error[1024]{};
  auto* asset=mj_loadXML(path,nullptr,error,sizeof(error));assert(asset);
  assert(model->opt.iterations==asset->opt.iterations);
  assert(model->opt.ls_iterations==asset->opt.ls_iterations);
  for(const auto& name:sim.body_joint_names()) {
    const int j=mj_name2id(model,mjOBJ_JOINT,name.c_str());
    const int a=mj_name2id(model,mjOBJ_ACTUATOR,name.c_str());
    assert(model->dof_armature[model->jnt_dofadr[j]]==asset->dof_armature[asset->jnt_dofadr[j]]);
    assert(model->actuator_forcelimited[a]);
    for(int side=0;side<2;++side)
      assert(model->actuator_forcerange[2*a+side]==asset->actuator_forcerange[2*a+side]);
  }
  mj_deleteModel(asset);
  const int joint=mj_name2id(model,mjOBJ_JOINT,"left_wrist_yaw_joint");
  const int actuator=mj_name2id(model,mjOBJ_ACTUATOR,"left_wrist_yaw_joint");
  assert(model->dof_armature[model->jnt_dofadr[joint]]==.0021812);
  assert(model->actuator_forcerange[2*actuator+1]==5);
  assert(!model->actuator_ctrllimited[actuator]);
  model->opt.gravity[0]=model->opt.gravity[1]=model->opt.gravity[2]=0;
  model->opt.disableflags|=mjDSBL_CONTACT;
  sim.set_elastic_band(false,.6);
  simulator::Command command;
  for(size_t i=0;i<sim.body_joint_names().size();++i) {
    command.q[i]=sim.snapshot().q[i];command.kp[i]=16.778327f;command.kd[i]=1.0681415f;
  }
  // A large absolute target at zero position error must produce zero torque,
  // even when kp*q exceeds the final effort limit.
  data->qpos[model->jnt_qposadr[joint]]=.7;
  command.q[21]=.7f;
  mj_forward(model,data);
  sim.set_command(command,0);sim.step(0);
  assert(std::abs(data->actuator_force[actuator])<1e-5);
  // This wrist inertia and damping must settle without the old 100 Hz limit cycle.
  command.q[21]=.2f;
  for(int i=0;i<400;++i) {
    const auto now=static_cast<uint64_t>(i)*5'000'000;
    sim.set_command(command,now);sim.step(now);
    assert(std::abs(data->actuator_force[actuator])<=5.00001);
  }
  assert(std::abs(sim.snapshot().q[21]-.2f)<.001);
  assert(std::abs(sim.snapshot().dq[21])<.001);
  // Both proportional and damping terms disappear on command timeout.
  sim.step(3'000'000'000);
  assert(model->actuator_biasprm[mjNBIAS*actuator+1]==0);
  assert(model->actuator_biasprm[mjNBIAS*actuator+2]==0);
  assert(data->ctrl[actuator]==0);
}

int main() {
  check(SIM_TEST_MODEL,true);
  check(SIM_TEST_BODY_MODEL,false);
}
