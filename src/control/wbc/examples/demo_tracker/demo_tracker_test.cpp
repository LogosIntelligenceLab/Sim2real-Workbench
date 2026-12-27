#include <wbc/policy_extension.hpp>

#include <cassert>
#include <dlfcn.h>
#include <memory>

struct Samples final : wbc::ReferenceReader {
  bool ready = false;
  std::uint64_t stream = 1;
  bool sample(unsigned delay_ms, wbc::ReferenceFrame* frames, std::size_t count,
              std::uint64_t& generation) override {
    assert(delay_ms == 80 && count == 1);
    if (!ready) return false;
    frames[0].joint_pos.resize(256);
    frames[0].joint_pos[255] = 0.25f;
    generation = stream;
    return true;
  }
};

int main(int argc, char** argv) {
  assert(argc == 3);
  void* library = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
  assert(library);
  auto create = reinterpret_cast<wbc::CreatePolicyV2>(dlsym(library, "sim2real_wbc_create_v2"));
  assert(create);
  Samples samples;
  wbc::PolicyLayout layout{"wide", {}};
  for (int i = 0; i < 256; ++i) layout.joints.push_back("axis_" + std::to_string(i));
  std::unique_ptr<wbc::Policy> policy(create(argv[2], &samples, &layout));
  assert(!policy->can_enter());
  samples.ready = true;
  assert(policy->can_enter());
  policy->enter({});
  const auto command = policy->step({}, {});
  assert(command && command->q_target[255] == 0.25f && command->kp[255] == 12);
  for (auto* values : {&command->q_target, &command->dq_target, &command->tau_ff, &command->kp, &command->kd})
    assert(values->size() == layout.joints.size());
  assert(policy->safety_orientation() && policy->abort_reason().empty());
  ++samples.stream;
  assert(!policy->step({}, {}) && !policy->abort_reason().empty());
  assert(policy->can_enter());
  policy->enter({});
  assert(policy->step({}, {}) && policy->abort_reason().empty());
  samples.ready = false;
  assert(!policy->step({}, {}) && !policy->abort_reason().empty());
  policy.reset();
  assert(dlclose(library) == 0);
}
