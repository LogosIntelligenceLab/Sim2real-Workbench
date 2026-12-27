#include "umr/solver.hpp"
#include "umr/hip_bend.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace umr {
std::vector<double> Solver::solve_hybrid(const Surface& human,const std::vector<double>& planned,
    const std::vector<double>& published,const HybridOptions& opt,HybridStats& stats,
    const std::vector<double>& entry,double weight,double hip_bend,double entry_bend) {
  const int n=columns_.size(),fixed=18,reduced=24; // Six fixed dummy root columns, one hip bend, waist/arms.
  if(n!=35||planned.size()!=36||published.size()!=36||entry.size()!=36||
     !std::isfinite(hip_bend)||!std::isfinite(weight)||weight<0||weight>1||!human.points.allFinite()||!human.normals.allFinite())
    throw std::invalid_argument("Invalid upper-body IK targets");
  for(const auto* q:{&planned,&published,&entry}) {
    for(double v:*q)if(!std::isfinite(v))throw std::invalid_argument("Nonfinite upper-body IK pose");
    if(Eigen::Map<const Eigen::Vector4d>(q->data()+3).norm()<1e-8)throw std::invalid_argument("Invalid upper-body IK quaternion");
  }
  auto* m=model_.get();auto* d=data_.get();auto nominal=planned;
  // Mode exit interpolates the nominal pose. During locomotion the nominal
  // stays on Planner; the only base adjustment is the coupled hip hinge below.
  if(!human.points.rows()&&weight<1.) {
    set_pose(entry);const std::vector<double> from(d->qpos,d->qpos+m->nq);
    set_pose(planned);std::vector<double> delta(m->nv),to(d->qpos,d->qpos+m->nq),blend=from;
    mj_differentiatePos(m,delta.data(),1.,from.data(),to.data());mj_integratePos(m,blend.data(),delta.data(),weight);
    std::copy_n(blend.begin(),7,nominal.begin());for(size_t j=0;j<qi_.size();++j)nominal[7+j]=blend[qi_[j]];
  }
  auto normals=[&] {
    Points result(slots_.size(),3);
    for(size_t i=0;i<slots_.size();++i) {
      const auto& s=slots_[i];
      result.row(i)=(Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(d->geom_xmat+9*s.geom)*s.normal).transpose();
    }
    return result;
  };
  set_pose(nominal);Surface target=human;const auto planned_points=points(),planned_normals=normals();
  if(!target.points.rows()){target.points=planned_points;target.normals=planned_normals;}
  if(target.points.rows()!=int(slots_.size()))throw std::invalid_argument("Upper-body IK surface binding mismatch");
  const auto pivot=hip_bend_pivot(m);
  // Transport entry targets, including its hinge offset, with the current base.
  auto entry_pose=nominal;std::copy(entry.begin()+19,entry.end(),entry_pose.begin()+19);apply_hip_bend(entry_pose,entry_bend,pivot);set_pose(entry_pose);
  const auto entry_points=points(),entry_normals=normals();
  for(size_t i=0;i<slots_.size();++i) {
    const auto& part=parts_[slots_[i].part];
    const bool lower=part=="leftUpLeg"||part=="rightUpLeg"||part=="leftLeg"||part=="rightLeg"||part=="leftFoot"||part=="rightFoot";
    if(lower){target.points.row(i)=planned_points.row(i);target.normals.row(i)=planned_normals.row(i);}
    else {
      target.points.row(i)=(1-weight)*entry_points.row(i)+weight*target.points.row(i);
      target.normals.row(i)=(1-weight)*entry_normals.row(i)+weight*target.normals.row(i);
      const double length=target.normals.row(i).norm();if(length>1e-12)target.normals.row(i)/=length;
    }
  }
  double lo=-opt.hip_max,hi=opt.hip_max;
  for(int j:{0,6}){lo=std::max(lo,nominal[7+j]-limits_[j].second);hi=std::min(hi,nominal[7+j]-limits_[j].first);}
  if(lo>hi)throw std::invalid_argument("No feasible hip bend within physical joint limits");
  hip_bend=std::clamp(hip_bend,lo,hi);const double origin_bend=hip_bend;
  auto upper=nominal;std::copy(published.begin()+19,published.end(),upper.begin()+19);
  auto set_bend=[&](double angle){auto q=upper;apply_hip_bend(q,angle,pivot);set_pose(q);};
  set_bend(hip_bend);const std::vector<double> origin(d->qpos,d->qpos+m->nq);
  if(weight>0.)for(int iteration=0;iteration<opt.iterations;++iteration) {
    auto full=linearize(target,false);
    // Exact hinge tangent: free-joint translation is world-frame, angular
    // velocity is pelvis-local. This makes every leg Jacobian cancel to zero.
    Eigen::MatrixXd map=Eigen::MatrixXd::Zero(n,reduced);
    const Eigen::Quaterniond root(d->qpos[3],d->qpos[4],d->qpos[5],d->qpos[6]);
    map.block<3,1>(0,6)=-(root*Eigen::Vector3d::UnitY().cross(Eigen::Vector3d(pivot[0],pivot[1],pivot[2])));
    map(4,6)=1.;map(6,6)=-1.;map(12,6)=-1.;
    for(int c=fixed;c<n;++c)map(c,7+c-fixed)=1.;
    Problem problem;problem.jacobian=full.jacobian*map;problem.residual=full.residual;
    const int row=problem.jacobian.rows();problem.jacobian.conservativeResize(row+18,Eigen::NoChange);problem.residual.conservativeResize(row+18);
    problem.jacobian.bottomRows(18).setZero();
    problem.jacobian(row,6)=std::sqrt(opt.hip_cost);problem.residual[row]=std::sqrt(opt.hip_cost)*hip_bend;
    for(int c=fixed;c<n;++c){problem.jacobian(row+1+c-fixed,7+c-fixed)=std::sqrt(opt.posture_cost);problem.residual[row+1+c-fixed]=std::sqrt(opt.posture_cost)*(d->qpos[qi_[c-6]]-nominal[7+c-6]);}
    problem.lower=Eigen::VectorXd::Zero(reduced);problem.upper=problem.lower;
    problem.lower[6]=std::max(lo,origin_bend-.02*opt.hip_velocity)-hip_bend;
    problem.upper[6]=std::min(hi,origin_bend+.02*opt.hip_velocity)-hip_bend;
    for(int c=fixed;c<n;++c) {
      const double total=d->qpos[qi_[c-6]]-origin[qi_[c-6]],limit=.02*opt.joint_velocity;
      problem.lower[7+c-fixed]=std::max(full.lower[c],-limit-total);problem.upper[7+c-fixed]=std::min(full.upper[c],limit-total);
    }
    problem.inequalities=full.inequalities*map;problem.bounds=full.bounds;
    int rows=0;
    for(int r=0;r<problem.inequalities.rows();++r)if(problem.inequalities.row(r).squaredNorm()>1e-24){
      problem.inequalities.row(rows)=problem.inequalities.row(r);problem.bounds[rows++]=problem.bounds[r];
    }
    problem.inequalities.conservativeResize(rows,Eigen::NoChange);problem.bounds.conservativeResize(rows);
    const auto delta=conic_step(problem,opt_.damping,opt_.step_radius);
    const auto before_upper=upper;const double before_bend=hip_bend;
    const double floor_bound=std::min(-1e-6,floor_clearance());double fraction=1.;
    for(int attempt=0;attempt<13;++attempt) {
      hip_bend=std::clamp(before_bend+fraction*delta[6],lo,hi);upper=before_upper;
      for(int c=fixed;c<n;++c)upper[7+c-6]+=fraction*delta[7+c-fixed];
      set_bend(hip_bend);
      if(floor_clearance()>=floor_bound-1e-7)break;
      fraction=attempt==11?0.:fraction*.5;
    }
  }
  stats={};stats.floor_clearance=floor_clearance();stats.hip_bend=hip_bend;stats.hip_pivot=pivot;
  auto result=pose();
  // Non-hip joints remain byte-for-byte nominal. Root and hip pitch are the
  // exact coupled hinge, rather than coordinates repaired after full-body IK.
  for(int j=0;j<12;++j)if(j!=0&&j!=6)result[7+j]=nominal[7+j];
  stats.root_position_error=(Eigen::Map<const Eigen::Vector3d>(result.data())-Eigen::Map<const Eigen::Vector3d>(nominal.data())).norm();
  stats.root_rotation_error=std::abs(hip_bend);
  int feet[2];for(int i=0;i<2;++i)feet[i]=mj_name2id(m,mjOBJ_BODY,i?"right_ankle_roll_link":"left_ankle_roll_link");
  Eigen::Vector3d positions[2];Eigen::Matrix3d rotations[2];
  for(int i=0;i<2;++i){positions[i]=Eigen::Map<const Eigen::Vector3d>(d->xpos+3*feet[i]);rotations[i]=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(d->xmat+9*feet[i]);}
  set_pose(nominal);
  for(int i=0;i<2;++i){
    stats.foot_position_error=std::max(stats.foot_position_error,(positions[i]-Eigen::Map<const Eigen::Vector3d>(d->xpos+3*feet[i])).norm());
    stats.foot_rotation_error=std::max(stats.foot_rotation_error,Eigen::Quaterniond(rotations[i]).angularDistance(Eigen::Quaterniond(Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(d->xmat+9*feet[i]))));
  }
  set_pose(result);return result;
}
}
