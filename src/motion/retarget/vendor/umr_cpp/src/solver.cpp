// UMR constrained surface matching, ported from the pinned upstream MIT source.
// See ../SOURCE.md for supported source/scene scope and deliberate adaptations.
#include "umr/solver.hpp"
#include <Eigen/Sparse>
extern "C" {
#include <clarabel.h>
}
#include <algorithm>
#include <cmath>
#include <set>
#include <map>
#include <fstream>
#include <limits>
#include <filesystem>
#include <openssl/sha.h>
#include <stdexcept>

namespace umr {
namespace {
struct Csc {
  Eigen::SparseMatrix<double> matrix;
  std::vector<uintptr_t> col,row;
  ClarabelCscMatrix native;
  explicit Csc(const Eigen::MatrixXd &dense):matrix(dense.sparseView()) {
    matrix.makeCompressed();
    col.assign(matrix.outerIndexPtr(),matrix.outerIndexPtr()+matrix.cols()+1);
    row.assign(matrix.innerIndexPtr(),matrix.innerIndexPtr()+matrix.nonZeros());
    clarabel_CscMatrix_init(&native,matrix.rows(),matrix.cols(),col.data(),row.data(),matrix.valuePtr());
  }
};
Mat3 skew(const Vec &v) {
  Mat3 s;s<<0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0;return s;
}
std::vector<bool> contact_slots(const Surface &source,double threshold,int maximum,
                              const std::vector<bool> &eligible) {
  std::vector<int> active;
  for (int i=0;i<source.points.rows();++i)
    if (eligible[i] && source.points(i,2)<=threshold) active.push_back(i);
  if (maximum>0 && int(active.size())>maximum) {
    std::sort(active.begin(),active.end(),[&](int a,int b){return source.points(a,2)<source.points(b,2);});
    active.resize(maximum);
  }
  std::vector<bool> mask(source.points.rows(),false);for (int i:active) mask[i]=true;
  return mask;
}
}
Eigen::VectorXd conic_step(const Problem &p,double damping,double radius) {
  const int n=p.jacobian.cols(),linear=2*n+p.inequalities.rows();
  if (n<7 || p.lower.size()!=n || p.upper.size()!=n || radius<=0 || damping<=0)
    throw std::invalid_argument("Invalid UMR conic problem");
  Eigen::MatrixXd P=p.jacobian.transpose()*p.jacobian;
  P.diagonal().array()+=damping;
  // Clarabel consumes the upper triangle of the symmetric Hessian.
  P.triangularView<Eigen::StrictlyLower>().setZero();
  Eigen::VectorXd q=p.jacobian.transpose()*p.residual;
  Eigen::MatrixXd A=Eigen::MatrixXd::Zero(linear+1+n-6,n);
  Eigen::VectorXd b=Eigen::VectorXd::Zero(A.rows());
  A.topRows(n).setIdentity();A.middleRows(n,n)=-Eigen::MatrixXd::Identity(n,n);
  b.head(n)=p.upper;b.segment(n,n)=-p.lower;
  A.middleRows(2*n,p.inequalities.rows())=p.inequalities;
  b.segment(2*n,p.bounds.size())=p.bounds;
  b[linear]=radius;
  A.block(linear+1,6,n-6,n-6)=-Eigen::MatrixXd::Identity(n-6,n-6);
  Csc sparseP(P),sparseA(A);
  ClarabelSupportedConeT cones[]={ClarabelNonnegativeConeT(linear),ClarabelSecondOrderConeT(n-5)};
  auto settings=clarabel_DefaultSettings_default();settings.verbose=false;
  std::unique_ptr<ClarabelDefaultSolver,decltype(&clarabel_DefaultSolver_free)> solver(
      clarabel_DefaultSolver_new(&sparseP.native,q.data(),&sparseA.native,b.data(),2,cones,&settings),
      clarabel_DefaultSolver_free);
  if (!solver) throw std::runtime_error("Could not create Clarabel solver");
  clarabel_DefaultSolver_solve(solver.get());
  auto answer=clarabel_DefaultSolver_solution(solver.get());
  if (answer.status!=ClarabelSolved && answer.status!=ClarabelAlmostSolved)
    throw std::runtime_error("UMR Clarabel failed, status="+std::to_string(answer.status));
  Eigen::VectorXd x=Eigen::Map<const Eigen::VectorXd>(answer.x,n);
  return x.cwiseMax(p.lower).cwiseMin(p.upper);
}
Solver::Solver(const std::string &path,const Assets &assets,const Options &options)
    :model_(nullptr,mj_deleteModel),data_(nullptr,mj_deleteData),opt_(options) {
  if (!std::isfinite(opt_.hand_point_cost_scale) || opt_.hand_point_cost_scale<=0)
    throw std::invalid_argument("UMR hand_point_cost_scale must be finite and positive");
  std::ifstream file(path,std::ios::binary);
  std::string bytes{std::istreambuf_iterator<char>(file),{}};
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char*>(bytes.data()),bytes.size(),digest);
  constexpr char hex[]="0123456789abcdef";std::string hash;
  for (auto x:digest) {hash+=hex[x>>4];hash+=hex[x&15];}
  if (hash!=assets.manifest.at("robot_model_sha256"))
    throw std::runtime_error("UMR correspondence robot-model checksum mismatch");
  for (const auto &entry:assets.manifest.at("robot_asset_sha256").items()) {
    auto mesh=std::filesystem::path(path).parent_path()/entry.key();
    std::ifstream input(mesh,std::ios::binary);
    std::string contents{std::istreambuf_iterator<char>(input),{}};
    SHA256(reinterpret_cast<const unsigned char*>(contents.data()),contents.size(),digest);
    hash.clear();for (auto x:digest) {hash+=hex[x>>4];hash+=hex[x&15];}
    if (hash!=entry.value()) throw std::runtime_error("UMR robot mesh checksum mismatch: "+mesh.string());
  }
  char error[2048]{};model_.reset(mj_loadXML(path.c_str(),nullptr,error,sizeof(error)));
  if (!model_) throw std::runtime_error("UMR robot model: "+std::string(error));
  auto *m=model_.get();data_.reset(mj_makeData(m));
  columns_={0,1,2,3,4,5};
  const auto overrides=assets.manifest.at("joint_limits");
  for (const std::string &name:assets.manifest.at("robot_joint_names")) {
    int j=mj_name2id(m,mjOBJ_JOINT,name.c_str());
    if (j<0 || m->jnt_type[j]!=mjJNT_HINGE) throw std::runtime_error("Invalid UMR output joint: "+name);
    qi_.push_back(m->jnt_qposadr[j]);vi_.push_back(m->jnt_dofadr[j]);columns_.push_back(m->jnt_dofadr[j]);
    double lo=m->jnt_range[2*j],hi=m->jnt_range[2*j+1];
    if (!opt_.physical_joint_limits && overrides.contains(name)) {
      auto range=overrides.at(name);
      if (range[0].is_number()) lo=std::max(lo,range[0].get<double>());
      if (range[1].is_number()) hi=std::min(hi,range[1].get<double>());
    }
    if (lo>=hi) throw std::runtime_error("Empty UMR joint range: "+name);
    limits_.emplace_back(lo,hi);
  }
  if(qi_.empty())throw std::runtime_error("UMR requires named robot joints");
  const auto ordered=assets.manifest.at("robot_joint_names").get<std::vector<std::string>>();
  const auto lower=assets.manifest.value("lower_body_joint_names",std::vector<std::string>(ordered.begin(),ordered.begin()+std::min(std::size_t(15),ordered.size())));
  for(const auto& name:lower) {
    auto i=std::find(ordered.begin(),ordered.end(),name);
    if(i==ordered.end())throw std::runtime_error("Unknown UMR lower-body joint: "+name);
    fixed_joints_.push_back(int(i-ordered.begin()));
  }
  auto geoms=assets.integers("robot_geoms"),parts=assets.integers("part_ids");
  auto points=assets.floats("robot_points"),normals=assets.floats("robot_normals");
  auto pc=assets.floats("point_costs"),nc=assets.floats("normal_costs");
  parts_=assets.manifest.at("part_names").get<std::vector<std::string>>();
  for (int i=0;i<geoms.size();++i) {
    int gid=geoms(i,0),part=parts(i,0);
    if (gid<0 || gid>=m->ngeom || part<0 || size_t(part)>=parts_.size())
      throw std::runtime_error("Invalid UMR robot surface binding");
    const bool hand=parts_[part]=="leftHand" || parts_[part]=="rightHand";
    const double point_cost=pc(i,0)*(hand?opt_.hand_point_cost_scale:1.);
    slots_.push_back({gid,points.row(i).cast<double>().transpose(),normals.row(i).cast<double>().transpose(),point_cost,nc(i,0),part});
  }
  hand_bodies_.assign(m->nbody,false);
  if (opt_.ignore_hand_floor_collision || opt_.ignore_hand_ground_contact) {
    for (const char *name:{"left_wrist_roll_link","right_wrist_roll_link"}) {
      int body=mj_name2id(m,mjOBJ_BODY,name);
      if (body<0) throw std::runtime_error("Missing hand-floor exclusion root: "+std::string(name));
      hand_bodies_[body]=true;
    }
    for (int body=1;body<m->nbody;++body)
      hand_bodies_[body]=hand_bodies_[body] || hand_bodies_[m->body_parentid[body]];
  }
  for (int g=0;g<m->ngeom;++g) {
    if (m->geom_type[g]==mjGEOM_PLANE && m->geom_bodyid[g]==0) floor_=g;
    if (m->geom_bodyid[g]>0 && !(opt_.ignore_hand_floor_collision && hand_bodies_[m->geom_bodyid[g]]) && (m->geom_contype[g] || m->geom_conaffinity[g]))
      ground_geoms_.push_back(g);
  }
  for (const auto &slot:slots_)
    ground_slots_.push_back(opt_.flat_ground_constraints &&
        !(opt_.ignore_hand_ground_contact && hand_bodies_[m->geom_bodyid[slot.geom]]));
  const std::set<std::pair<std::string,std::string>> adjacent={
      {"leftHand","leftForeArm"},{"leftForeArm","leftArm"},{"leftArm","leftShoulder"},
      {"leftShoulder","torso"},{"rightHand","rightForeArm"},
      {"rightForeArm","rightArm"},{"rightArm","rightShoulder"},{"rightShoulder","torso"},
      {"head","torso"},{"torso","hips"},
      {"hips","leftUpLeg"},{"leftUpLeg","leftLeg"},{"leftLeg","leftFoot"},
      {"hips","rightUpLeg"},{"rightUpLeg","rightLeg"},{"rightLeg","rightFoot"}};
  for (int a=0;a<int(slots_.size());++a) for (int b=a+1;b<int(slots_.size());++b) {
    const auto pa=slots_[a].part,pb=slots_[b].part;
    if (pa==pb || adjacent.count({parts_[pa],parts_[pb]}) || adjacent.count({parts_[pb],parts_[pa]})) continue;
    nonadjacent_pairs_.push_back({a,b,std::min(pa,pb)*int(parts_.size())+std::max(pa,pb)});
  }
  if (opt_.flat_ground_constraints && floor_<0)
    throw std::runtime_error("UMR ground constraints require a world ground plane");
  forward();
  if (opt_.flat_ground_constraints &&
      (std::abs(data_->geom_xmat[9*floor_+8]-1.)>1e-9 || std::abs(data_->geom_xpos[3*floor_+2])>1e-9))
    throw std::runtime_error("UMR body deployment requires horizontal Z-up ground at z=0");
}
void Solver::forward() { mj_kinematics(model_.get(),data_.get());mj_comPos(model_.get(),data_.get()); }
void Solver::set_pose(const std::vector<double> &q) {
  if (q.size()!=7+qi_.size()) throw std::invalid_argument("UMR robot seed must contain root and the declared body joints");
  auto *m=model_.get();auto *d=data_.get();mju_copy(d->qpos,m->qpos0,m->nq);
  std::copy(q.begin(),q.begin()+7,d->qpos);
  for (size_t i=0;i<qi_.size();++i) d->qpos[qi_[i]]=std::clamp(q[7+i],limits_[i].first,limits_[i].second);
  mj_normalizeQuat(m,d->qpos);forward();previous_.clear();previous2_.clear();anchors_.clear();
}
std::vector<double> Solver::pose() const {
  auto *d=data_.get();std::vector<double> q(d->qpos,d->qpos+7);
  for (auto i:qi_) q.push_back(d->qpos[i]);
  return q;
}
double Solver::floor_clearance() const {
  double clearance=.05;
  if (floor_<0) return clearance;
  for (int geom:ground_geoms_) {
    double fromto[6];
    clearance=std::min(clearance,mj_geomDistance(model_.get(),data_.get(),geom,floor_,.05,fromto));
  }
  return clearance;
}
Points Solver::points() const {
  Points points(slots_.size(),3);auto *d=data_.get();
  for (size_t i=0;i<slots_.size();++i) {
    const auto &s=slots_[i];
    Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>> R(d->geom_xmat+9*s.geom);
    points.row(i)=(R*s.position+Eigen::Map<const Vec>(d->geom_xpos+3*s.geom)).transpose();
  }
  return points;
}
Eigen::MatrixXd Solver::point_jac(int slot,const Vec &point) const {
  auto *m=model_.get();Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> jp(3,m->nv);
  mj_jac(m,data_.get(),jp.data(),nullptr,point.data(),m->geom_bodyid[slots_[slot].geom]);
  Eigen::MatrixXd result(3,columns_.size());
  for (size_t c=0;c<columns_.size();++c) result.col(c)=jp.col(columns_[c]);
  return result;
}
Problem Solver::linearize(const Surface &source,bool history) const {
  const int n=columns_.size();auto *m=model_.get();auto *d=data_.get();
  if (source.points.rows()!=int(slots_.size()) || source.normals.rows()!=int(slots_.size()))
    throw std::invalid_argument("UMR source surface point count mismatch");
  auto pts=points();std::vector<Eigen::MatrixXd> jacobians(slots_.size());
  double lowest=std::numeric_limits<double>::infinity();
  for (int i=0;i<source.points.rows();++i)
    if (ground_slots_[i]) lowest=std::min(lowest,source.points(i,2));
  const auto ground=contact_slots(source,opt_.contact_threshold,opt_.max_ground_points,ground_slots_);
  for (size_t i=0;i<slots_.size();++i) jacobians[i]=point_jac(i,pts.row(i).transpose());
  std::vector<Eigen::RowVectorXd> rows,inequalities;std::vector<double> residuals,bounds;
  auto append=[&](const Eigen::MatrixXd &J,const Eigen::VectorXd &r,double weight) {
    for (int k=0;k<J.rows();++k) { rows.push_back(J.row(k)*weight);residuals.push_back(r[k]*weight); }
  };
  for (size_t i=0;i<slots_.size();++i) {
    const auto &s=slots_[i];Vec p=pts.row(i).transpose();
    if (s.point_cost>0) append(jacobians[i],p-source.points.row(i).transpose(),std::sqrt(s.point_cost));
    if (s.normal_cost>0) {
      Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>> R(d->geom_xmat+9*s.geom);
      Vec normal=R*s.normal;
      Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> jr(3,m->nv);
      mj_jac(m,d,nullptr,jr.data(),p.data(),m->geom_bodyid[s.geom]);
      Eigen::MatrixXd J(3,n);for (int c=0;c<n;++c) J.col(c)=jr.col(columns_[c]);
      append(-skew(normal)*J,normal-source.normals.row(i).transpose(),std::sqrt(s.normal_cost));
    }
    const double z=std::max(0.,source.points(i,2));
    if (ground[i]) {
      const double target=z<=opt_.snap_threshold?0.:z;
      const double strength=std::clamp((opt_.contact_threshold-(source.points(i,2)-lowest))/opt_.contact_threshold,.05,1.);
      Eigen::MatrixXd jz=jacobians[i].row(2);Eigen::VectorXd rz(1);rz[0]=p.z()-target;
      if (opt_.ground_cost>0) append(jz,rz,opt_.ground_cost*strength);
      auto anchor=anchors_.find(i);
      if (anchor!=anchors_.end() && opt_.anchor_cost>0) append(jacobians[i],p-anchor->second,opt_.anchor_cost*strength);
    }
  }
  // Both upstream source-contact modes, merged with the maximum pair weight.
  if (opt_.self_contact_cost>0) {
    struct Contact { int a,b;double distance,weight; };
    std::vector<Contact> nearby;std::map<int,Contact> nearest;
    for (const auto &pair:nonadjacent_pairs_) {
      double distance=(source.points.row(pair.a)-source.points.row(pair.b)).norm();
      Contact c{pair.a,pair.b,distance,1.};
      if (distance<=opt_.self_contact_threshold) nearby.push_back(c);
      auto it=nearest.find(pair.group);
      if (it==nearest.end() || distance<it->second.distance) nearest.insert_or_assign(pair.group,c);
    }
    auto by_distance=[](const Contact &a,const Contact &b){return a.distance<b.distance;};
    std::sort(nearby.begin(),nearby.end(),by_distance);
    if (nearby.size()>256) nearby.resize(256);
    std::vector<Contact> clearance;for (const auto &entry:nearest) clearance.push_back(entry.second);
    std::sort(clearance.begin(),clearance.end(),by_distance);
    std::map<std::pair<int,int>,Contact> merged;
    for (size_t k=0;k<clearance.size();++k) {
      auto c=clearance[k];c.weight=clearance.size()>1?1.-.9*k/(clearance.size()-1):1.;
      merged[{c.a,c.b}]=c;
    }
    for (const auto &c:nearby) merged[{c.a,c.b}]=c;
    for (const auto &entry:merged) {
      const auto &pair=entry.second;
      Vec delta=(pts.row(pair.a)-pts.row(pair.b)).transpose();double distance=delta.norm();
      if (distance>=pair.distance) continue;
      Vec direction;
      if (distance>1e-12) direction=delta/distance;
      else direction=(source.points.row(pair.a)-source.points.row(pair.b)).transpose()/std::max(pair.distance,1e-12);
      Eigen::MatrixXd J=direction.transpose()*(jacobians[pair.a]-jacobians[pair.b]);
      Eigen::VectorXd r(1);r[0]=distance-pair.distance;
      append(J,r,std::sqrt(opt_.self_contact_cost*pair.weight));
    }
  }
  if (history && !previous_.empty()) {
    Eigen::MatrixXd J=Eigen::MatrixXd::Zero(qi_.size(),n);J.rightCols(qi_.size()).setIdentity();
    auto q=pose();Eigen::VectorXd r(qi_.size());
    for (std::size_t j=0;j<qi_.size();++j) r[j]=q[7+j]-previous_[7+j];
    if (opt_.smooth>0) append(J,r,std::sqrt(opt_.smooth));
    if (!previous2_.empty() && opt_.temporal_smooth>0) {
      for (std::size_t j=0;j<qi_.size();++j) r[j]-=previous_[7+j]-previous2_[7+j];
      append(J,r,std::sqrt(opt_.temporal_smooth));
    }
  }
  // Upstream's default surface_slots_all floor cuts constrain heel and toe
  // together. A single closest collider witness can alternate between them
  // on successive GN steps, producing a two-pose cycle even for static input.
  std::vector<int> floor_slots;
  for (int i=0;i<pts.rows();++i)
    if (opt_.flat_ground_constraints && pts(i,2)<.05 &&
        !(opt_.ignore_hand_floor_collision && hand_bodies_[m->geom_bodyid[slots_[i].geom]])) floor_slots.push_back(i);
  if (floor_slots.size()>128) {
    std::partial_sort(floor_slots.begin(),floor_slots.begin()+128,floor_slots.end(),
        [&](int a,int b){return pts(a,2)==pts(b,2)?a<b:pts(a,2)<pts(b,2);});
    floor_slots.resize(128);
  }
  for (int slot:floor_slots) {
    inequalities.push_back(-jacobians[slot].row(2));
    bounds.push_back(pts(slot,2));
  }
  Problem p;p.jacobian.resize(rows.size(),n);p.residual.resize(rows.size());
  for (size_t r=0;r<rows.size();++r) {p.jacobian.row(r)=rows[r];p.residual[r]=residuals[r];}
  p.inequalities.resize(inequalities.size(),n);p.bounds.resize(bounds.size());
  for (size_t r=0;r<inequalities.size();++r) {p.inequalities.row(r)=inequalities[r];p.bounds[r]=bounds[r];}
  p.lower=Eigen::VectorXd::Constant(n,-1e20);p.upper=Eigen::VectorXd::Constant(n,1e20);
  for (std::size_t j=0;j<qi_.size();++j) {p.lower[6+j]=limits_[j].first-d->qpos[qi_[j]];p.upper[6+j]=limits_[j].second-d->qpos[qi_[j]];}
  return p;
}
std::vector<double> Solver::solve(const Surface &source,const std::vector<double> &seed,bool reset,
                                 const std::vector<double> *fixed_base) {
  if (fixed_base && fixed_base->size()!=7+qi_.size()) throw std::invalid_argument("UMR fixed base must match root and the declared body joints");
  if (reset || previous_.empty()) set_pose(seed);
  auto restore_base=[&]() {
    if (!fixed_base) return;
    std::copy_n(fixed_base->begin(),7,data_->qpos);
    for (int j:fixed_joints_) data_->qpos[qi_[j]]=(*fixed_base)[7+j];
    forward();
  };
  restore_base();
  auto current=points();
  const auto anchored=contact_slots(source,opt_.snap_threshold,opt_.max_ground_points,ground_slots_);
  for (size_t i=0;i<slots_.size();++i) {
    if (anchored[i]) {
      if (!anchors_.count(i)) anchors_.emplace(i,Vec(current(i,0),current(i,1),0.));
    } else anchors_.erase(i);
  }
  last_anchor_count=anchors_.size();
  int iterations=previous_.empty()?opt_.initial_iterations:opt_.iterations;
  for (int it=0;it<iterations;++it) {
    auto problem=linearize(source,!previous_.empty());
    if (fixed_base) {
      problem.lower.head(6).setZero();problem.upper.head(6).setZero();
      for(int j:fixed_joints_)problem.lower[6+j]=problem.upper[6+j]=0.;
      // Constant floor rows belong to the preserved baseline. They cannot be
      // corrected by arms, including tiny residuals from its finite GN step.
      int rows=0;
      for (int r=0;r<problem.inequalities.rows();++r) {
        double norm=0;
        for(int j=0;j<int(qi_.size());++j)if(std::find(fixed_joints_.begin(),fixed_joints_.end(),j)==fixed_joints_.end())norm+=std::pow(problem.inequalities(r,6+j),2);
        if(norm<1e-24)continue;
        problem.inequalities.row(rows)=problem.inequalities.row(r);
        problem.bounds[rows++]=problem.bounds[r];
      }
      problem.inequalities.conservativeResize(rows,Eigen::NoChange);
      problem.bounds.conservativeResize(rows);
    }
    auto delta=conic_step(problem,opt_.damping,opt_.step_radius);
    if (fixed_base) {delta.head(6).setZero();for(int j:fixed_joints_)delta[6+j]=0.;}
    const auto before=pose();
    const double allowed_floor=opt_.flat_ground_constraints && fixed_base?std::min(-1e-6,floor_clearance()):0.;
    std::vector<double> velocity(model_->nv,0.);
    for (size_t c=0;c<columns_.size();++c) velocity[columns_[c]]=delta[c];
    mj_integratePos(model_.get(),data_->qpos,velocity.data(),1.);
    for (std::size_t j=0;j<qi_.size();++j) data_->qpos[qi_[j]]=std::clamp(data_->qpos[qi_[j]],limits_[j].first,limits_[j].second);
    forward();
    restore_base();
    // A linearized floor inequality can be violated by finite joint/root
    // rotations. Restore flat-floor feasibility with the minimum vertical
    // root translation; retain all local joint angles and source timing.
    const double clearance=opt_.flat_ground_constraints?floor_clearance():0.;
    if (opt_.flat_ground_constraints && fixed_base) {
      // Backtrack only arms if their nonlinear motion crosses the floor.
      // Never repair an arm step by translating the preserved pelvis.
      if (clearance<allowed_floor) {
        const auto candidate=pose();
        double fraction=1.;
        for (int attempt=0;attempt<12 && floor_clearance()<allowed_floor;++attempt) {
          fraction=attempt==11?0.:fraction*.5;
          for (int j=0;j<int(qi_.size());++j)
            if(std::find(fixed_joints_.begin(),fixed_joints_.end(),j)==fixed_joints_.end())
            data_->qpos[qi_[j]]=before[7+j]+fraction*(candidate[7+j]-before[7+j]);
          forward();
        }
      }
    } else if (clearance < -1e-6) {data_->qpos[2]+=-clearance+1e-7;forward();}
    last_cost=problem.residual.squaredNorm()/std::max<Eigen::Index>(1,problem.residual.size());
  }
  auto result=pose();previous2_=previous_;previous_=result;return result;
}
} // namespace umr
