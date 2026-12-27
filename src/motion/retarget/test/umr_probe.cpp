#include "umr/solver.hpp"
#include <Eigen/Geometry>
#include <fstream>
#include <iostream>
using Json=nlohmann::json;

template<class T> Json array(const Eigen::MatrixBase<T> &m) {
  Json result=Json::array();
  for (int r=0;r<m.rows();++r) {Json row=Json::array();for (int c=0;c<m.cols();++c) row.push_back(m(r,c));result.push_back(row);}
  return result;
}
Eigen::MatrixXd matrix(const Json &x) {
  int rows=x.size(),cols=rows?x[0].size():0;Eigen::MatrixXd result(rows,cols);
  for (int r=0;r<rows;++r) for (int c=0;c<cols;++c) result(r,c)=x.at(r).at(c).get<double>();return result;
}
Eigen::VectorXd vector(const Json &x) {
  auto v=x.get<std::vector<double>>();return Eigen::Map<Eigen::VectorXd>(v.data(),v.size());
}
int main(int argc,char **argv) {
  try {
    std::unique_ptr<umr::Assets> assets;std::unique_ptr<umr::Smplh> human;std::unique_ptr<umr::Solver> robot;
    if (argc>=3) {
      assets=std::make_unique<umr::Assets>(argv[1]);
      human=std::make_unique<umr::Smplh>(*assets,argc>4?std::stod(argv[4]):1.);
      umr::Options opt;if (argc>3) opt.initial_iterations=std::stoi(argv[3]);
      if (argc>5) opt.ignore_hand_floor_collision=std::stoi(argv[5])!=0;
      if (argc>6) opt.ignore_hand_ground_contact=std::stoi(argv[6])!=0;
      if (argc>7) opt.hand_point_cost_scale=std::stod(argv[7]);
      robot=std::make_unique<umr::Solver>(argv[2],*assets,opt);
    }
    std::string line;
    while (std::getline(std::cin,line)) {
      auto f=Json::parse(line);Json out;
      const auto action=f.value("action",std::string("pose"));
      if (action=="qp") {
        umr::Problem p;p.jacobian=matrix(f.at("jacobian"));p.residual=vector(f.at("residual"));
        p.lower=vector(f.at("lower"));p.upper=vector(f.at("upper"));
        p.inequalities=matrix(f.at("inequalities"));p.bounds=vector(f.at("bounds"));
        if (p.inequalities.rows()==0) p.inequalities.resize(0,p.jacobian.cols());
        auto x=umr::conic_step(p,f.value("damping",.01),f.value("radius",.4));
        out["delta"]=std::vector<double>(x.data(),x.data()+x.size());
      } else if (action=="pose") {
        if (!human) throw std::runtime_error("Supply manifest and robot model");
        auto root=vector(f.at("root"));umr::Rotations local;
        for (int i=0;i<52;++i) {const auto q=f.at("local_wxyz").at(i);local[i]=Eigen::Quaterniond(q[0],q[1],q[2],q[3]).normalized().toRotationMatrix();}
        umr::Points arms;
        if (f.contains("arm_positions")) arms=matrix(f.at("arm_positions"));
        auto s=human->pose(local,root,f.contains("arm_positions")?&arms:nullptr,nullptr,f.value("arm_reach_scale",1.));out={{"vertices",array(s.vertices)},{"joints",array(s.joints)},{"points",array(s.points)},{"normals",array(s.normals)}};
      } else if (action=="solve") {
        if (!robot) throw std::runtime_error("Supply manifest and robot model");
        umr::Surface s;s.points=matrix(f.at("points"));s.normals=matrix(f.at("normals"));
        auto q=robot->solve(s,f.at("qpos").get<std::vector<double>>(),f.value("reset",true));
        out={{"qpos",q},{"floor_clearance",robot->floor_clearance()},{"anchor_count",robot->last_anchor_count}};
      } else if (action=="linearize") {
        if (!robot) throw std::runtime_error("Supply manifest and robot model");
        robot->set_pose(f.at("qpos").get<std::vector<double>>());
        umr::Surface s;s.points=matrix(f.at("points"));s.normals=matrix(f.at("normals"));
        auto p=robot->linearize(s,false);
        out={{"jacobian",array(p.jacobian)},{"residual",array(p.residual)},
             {"inequalities",array(p.inequalities)},{"bounds",array(p.bounds)},
             {"robot_points",array(robot->points())}};
      } else throw std::runtime_error("Unknown UMR probe action");
      std::cout<<out.dump()<<'\n';
    }
  } catch (const std::exception &e) {std::cerr<<e.what()<<'\n';return 1;}
}
