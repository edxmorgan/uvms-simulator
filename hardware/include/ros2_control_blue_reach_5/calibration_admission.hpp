#pragma once
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <Eigen/Dense>

namespace uvms::calibration {
template<class Parameters>
std::vector<double> read(const Parameters &parameters, const std::string &name, size_t count) {
  auto admission=parameters.find("calibration_validated"), value=parameters.find(name);
  if(admission==parameters.end() || admission->second!="true" || value==parameters.end())
    throw std::invalid_argument("disturbance_ekf requires a validated calibration model: "+name);
  std::istringstream input(value->second);
  std::vector<double> result; double x;
  while(input>>x) {
    if(!std::isfinite(x)) throw std::invalid_argument("Nonfinite calibration parameter");
    result.push_back(x);
  }
  if(!input.eof() || result.size()!=count)
    throw std::invalid_argument("Invalid calibration parameter vector: "+name);
  return result;
}
template<class Parameters>
std::vector<double> vehicle(const Parameters &parameters) {
  auto p=read(parameters,"calibrated_vehicle_parameters",27);
  Eigen::Matrix<double,6,6> mass=Eigen::Matrix<double,6,6>::Zero();
  mass.diagonal()<<p[0],p[1],p[2],p[7],p[8],p[9];
  mass(0,4)=p[3];mass(4,0)=p[6];mass(1,3)=p[4];mass(3,1)=p[5];
  if((mass-mass.transpose()).norm()>1e-7 || p[10]<=0 || p[11]<0)
    throw std::invalid_argument("Nonphysical vehicle calibration model");
  Eigen::LLT<Eigen::Matrix<double,6,6>> factor(mass);
  if(factor.info()!=Eigen::Success) throw std::invalid_argument("Nonpositive vehicle inertia");
  for(int i=15;i<27;++i) if(p[i]>1e-7) throw std::invalid_argument("Invalid calibrated drag");
  p.resize(33,0.); // The qualification model is zero current.
  return p;
}
}
