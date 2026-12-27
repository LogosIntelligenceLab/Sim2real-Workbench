#include "umr/solver.hpp"
#include <cassert>
#include <iostream>
int main() {
  umr::Problem p;p.jacobian=Eigen::MatrixXd::Identity(9,9);p.residual=Eigen::VectorXd::Constant(9,-.3);
  p.lower=Eigen::VectorXd::Constant(9,-1.);p.upper=Eigen::VectorXd::Constant(9,1.);
  p.inequalities=Eigen::MatrixXd::Zero(1,9);p.inequalities(0,2)=-1.;p.bounds=Eigen::VectorXd::Constant(1,-.5);
  auto x=umr::conic_step(p,.01,.2);
  assert(std::abs(x[0]-.3/1.01)<1e-6);assert(x[2]>=.5-1e-7);
  assert(std::abs(x.tail(3).norm()-.2)<1e-6);
  std::cout<<"native linear and L2 constraints passed\n";
}
