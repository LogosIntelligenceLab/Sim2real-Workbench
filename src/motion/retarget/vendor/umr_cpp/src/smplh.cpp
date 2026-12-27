#include "umr/smplh.hpp"
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <openssl/sha.h>
#include <stdexcept>

namespace umr {
Assets::Assets(const std::string &path) {
  std::ifstream meta(path);
  if (!meta) throw std::runtime_error("Missing UMR manifest: "+path);
  meta >> manifest;
  if (manifest.at("format") != "sim2real_umr_smplh_v1")
    throw std::runtime_error("Unsupported UMR asset format");
  auto binary=std::filesystem::path(path).parent_path()/"assets.bin";
  std::ifstream stream(binary,std::ios::binary);
  if (!stream) throw std::runtime_error("Missing UMR asset binary: "+binary.string());
  bytes_=std::vector<char>(std::istreambuf_iterator<char>(stream),{});
  if (bytes_.size()!=manifest.at("bytes").get<size_t>())
    throw std::runtime_error("UMR asset size mismatch");
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char*>(bytes_.data()),bytes_.size(),digest);
  constexpr char hex[]="0123456789abcdef";std::string hash;
  for (auto x:digest) { hash+=hex[x>>4];hash+=hex[x&15]; }
  if (hash!=manifest.at("asset_sha256")) throw std::runtime_error("UMR asset checksum mismatch");
}

template<class Matrix> Matrix read_array(const nlohmann::json &entry,
                                         const std::vector<char> &bytes,
                                         const char *expected) {
  const auto shape=entry.at("shape").get<std::vector<int>>();
  if (entry.at("dtype")!=expected || shape.empty() || shape.size()>2 ||
      shape[0]<=0 || (shape.size()==2 && shape[1]<=0))
    throw std::runtime_error("Invalid UMR array layout");
  Matrix result(shape[0],shape.size()==2?shape[1]:1);
  auto offset=entry.at("offset").get<size_t>();
  auto count=size_t(result.size())*sizeof(typename Matrix::Scalar);
  if (offset>bytes.size() || count>bytes.size()-offset)
    throw std::runtime_error("UMR array exceeds asset binary");
  std::memcpy(result.data(),bytes.data()+offset,count);
  return result;
}
FloatMatrix Assets::floats(const std::string &name) const {
  return read_array<FloatMatrix>(manifest.at("arrays").at(name),bytes_,"float32");
}
IntMatrix Assets::integers(const std::string &name) const {
  return read_array<IntMatrix>(manifest.at("arrays").at(name),bytes_,"int32");
}
Smplh::Smplh(const Assets &a,double arm_scale):arm_scale_(arm_scale) {
  if (!std::isfinite(arm_scale) || arm_scale<1. || arm_scale>1.5)
    throw std::invalid_argument("UMR template_arm_scale must be finite and in [1, 1.5]");
  vertices_=a.floats("vertices").cast<double>();
  joints_=a.floats("joints").cast<double>();
  posedirs_=a.floats("posedirs");bary_=a.floats("source_bary");
  normal_coeff_=a.floats("normal_coeff");faces_=a.integers("source_faces");
  const auto p=a.integers("parents");const auto w=a.floats("weights");
  if (joints_.rows()!=52 || vertices_.cols()!=3 || w.rows()!=vertices_.rows() ||
      w.cols()!=52 || p.size()!=52 || posedirs_.rows()!=3*vertices_.rows() ||
      posedirs_.cols()!=459 || faces_.cols()!=3 || bary_.rows()!=faces_.rows() ||
      normal_coeff_.rows()!=faces_.rows()) throw std::runtime_error("Invalid SMPL-H asset dimensions");
  for (int j=0;j<52;++j) {
    parents_[j]=p(j,0);
    if ((j==0 && parents_[j]!=-1) || (j && (parents_[j]<0 || parents_[j]>=j)))
      throw std::runtime_error("Invalid SMPL-H parent tree");
  }
  weights_.resize(vertices_.rows());
  for (int i=0;i<w.rows();++i) {
    double sum=0;int dominant=0;
    for (int j=0;j<52;++j) {
      double weight=w(i,j);sum+=weight;
      if (weight>0) weights_[i].push_back({j,weight});
      if (weight>w(i,dominant)) dominant=j;
    }
    if (std::abs(sum-1)>1e-5) throw std::runtime_error("SMPL-H skin weights do not sum to one");
    if (dominant==7 || dominant==8 || dominant==10 || dominant==11) foot_vertices_.push_back(i);
  }
  for (int i=0;i<faces_.size();++i)
    if (faces_.data()[i]<0 || faces_.data()[i]>=vertices_.rows())
      throw std::runtime_error("Invalid SMPL-H surface binding");
  if (arm_scale!=1.) {
    // Morph the rest skeleton and skin together. Upper/forearms stretch only
    // along their bone axes; wrists and fingers translate without changing
    // hand size. Keep the original topology and triangle/barycentric bindings.
    const Points original=joints_;
    Rotations stretch;
    for (auto &s:stretch) s.setIdentity();
    for (int j=1;j<52;++j) {
      const int p=parents_[j];
      const double scale=(j==18 || j==19 || j==20 || j==21)?arm_scale:1.;
      joints_.row(j)=joints_.row(p)+scale*(original.row(j)-original.row(p));
    }
    for (int j:{16,17,18,19}) {
      const Vec axis=(original.row(j+2)-original.row(j)).normalized().transpose();
      stretch[j]+=(arm_scale-1.)*axis*axis.transpose();
    }
    for (int i=0;i<vertices_.rows();++i) {
      const Vec rest=vertices_.row(i).transpose();
      Vec offset=Vec::Zero();Mat3 differential=Mat3::Identity();
      for (const auto &w:weights_[i]) {
        const Mat3 delta=stretch[w.joint]-Mat3::Identity();
        offset+=w.weight*((joints_.row(w.joint)-original.row(w.joint)).transpose()+
                         delta*(rest-original.row(w.joint).transpose()));
        differential+=w.weight*delta;
      }
      vertices_.row(i)+=offset.transpose();
      // Pose corrections are displacements in the same rest geometry.
      posedirs_.middleRows(3*i,3)=(differential.cast<float>()*posedirs_.middleRows(3*i,3)).eval();
    }
  }
}
Surface Smplh::pose(const Rotations &local,const Vec &root,
                    const Points *arm_positions,Rotations *fitted_global,double arm_reach_scale) const {
  if (!std::isfinite(arm_reach_scale) || arm_reach_scale<1. || arm_reach_scale>1.5 ||
      (!arm_positions && arm_reach_scale!=1.))
    throw std::invalid_argument("UMR arm reach scale requires measured arms and a value in [1, 1.5]");
  Rotations global;
  Surface s;s.joints.resize(52,3);s.vertices.resize(vertices_.rows(),3);
  global[0]=local[0];s.joints.row(0)=root.transpose();
  Eigen::Matrix<float,459,1> feature;
  for (int j=1;j<52;++j) {
    const int p=parents_[j];global[j]=global[p]*local[j];
    s.joints.row(j)=s.joints.row(p)+(global[p]*(joints_.row(j)-joints_.row(p)).transpose()).transpose();
  }
  Rotations skin_rotation=global;
  if (arm_positions) {
    if (arm_positions->rows()!=6 || !arm_positions->allFinite())
      throw std::invalid_argument("UMR arm positions require six finite XYZ joints");
    s.joints.middleRows(16,6)=*arm_positions;
    // The same shoulder-relative gain on both sides extends reach in every
    // direction. It does not reference a floor or alter the robot skeleton.
    if (arm_reach_scale!=1.) {
      for (int j:{18,19,20,21}) {
        const int shoulder=16+(j%2);
        s.joints.row(j)=s.joints.row(shoulder)+arm_reach_scale*(s.joints.row(j)-s.joints.row(shoulder));
      }
    }
    // Minimal swing preserves the measured twist. Axial scaling fits bone
    // lengths while retaining the wrist orientation and original hand size.
    // Shoulders connect through the collars; torso and leg joints stay fixed.
    for (int child:{16,17,18,19,20,21}) {
      const int p=parents_[child];
      const Vec rest=(joints_.row(child)-joints_.row(p)).transpose();
      const Vec measured=(s.joints.row(child)-s.joints.row(p)).transpose();
      if (measured.norm()<1e-6)
        throw std::invalid_argument("Degenerate UMR measured arm segment");
      const Vec axis=rest.normalized();
      global[p]=Eigen::Quaterniond::FromTwoVectors(global[p]*rest,measured).toRotationMatrix()*global[p];
      const Mat3 stretch=Mat3::Identity()+(measured.norm()/rest.norm()-1.)*axis*axis.transpose();
      skin_rotation[p]=global[p]*stretch;
    }
    for (int j=22;j<52;++j) {
      const int p=parents_[j];
      s.joints.row(j)=s.joints.row(p)+(global[p]*(joints_.row(j)-joints_.row(p)).transpose()).transpose();
    }
  }
  for (int j=1;j<52;++j) {
    const Mat3 rotation=(arm_positions ? Mat3(global[parents_[j]].transpose()*global[j]) : local[j])-Mat3::Identity();
    for (int r=0;r<3;++r) for (int c=0;c<3;++c)
      feature[(j-1)*9+r*3+c]=float(rotation(r,c));
  }
  if (fitted_global) *fitted_global=global;
  Eigen::VectorXf corrective=posedirs_*feature;
  for (int i=0;i<vertices_.rows();++i) {
    Vec rest=vertices_.row(i).transpose()+corrective.segment<3>(3*i).cast<double>();
    Vec point=Vec::Zero();
    for (const auto &w:weights_[i])
      point+=w.weight*(skin_rotation[w.joint]*(rest-joints_.row(w.joint).transpose())+s.joints.row(w.joint).transpose());
    s.vertices.row(i)=point.transpose();
  }
  s.points.resize(faces_.rows(),3);s.normals.resize(faces_.rows(),3);
  for (int i=0;i<faces_.rows();++i) {
    Vec a=s.vertices.row(faces_(i,0)),b=s.vertices.row(faces_(i,1)),c=s.vertices.row(faces_(i,2));
    s.points.row(i)=(bary_(i,0)*a+bary_(i,1)*b+bary_(i,2)*c).transpose();
    Vec e=b-a,n=e.cross(c-a);
    if (e.norm()<1e-12 || n.norm()<1e-12) throw std::runtime_error("Degenerate posed surface triangle");
    e.normalize();n.normalize();Mat3 basis;basis.col(0)=e;basis.col(1)=n.cross(e);basis.col(2)=n;
    s.normals.row(i)=(basis*normal_coeff_.row(i).cast<double>().transpose()).normalized().transpose();
  }
  return s;
}
double Smplh::foot_bottom(const Surface &s) const {
  double z=std::numeric_limits<double>::infinity();
  for (auto i:foot_vertices_) z=std::min(z,s.vertices(i,2));
  return z;
}
} // namespace umr
