// Offline excitation qualification: consume the exact references exported by the
// menu generator. Known coefficients synthesize inputs only, never solver priors.
#include "ros2_control_blue_reach_5/arm_identifier.hpp"
#include "ros2_control_blue_reach_5/nominal_arm_parameters.hpp"
#include "ros2_control_blue_reach_5/nominal_vehicle_parameters.hpp"
#include "ros2_control_blue_reach_5/vehicle_identifier.hpp"
#include "ros2_control_blue_reach_5/identification_sample.hpp"
#include "vehicle_regressor.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <array>
namespace ai=uvms::arm_identification;
namespace vi=uvms::identification;
using namespace ros2_control_blue_reach_5;

int main(int argc,char** argv) {
 try {
  if(argc!=3) throw std::invalid_argument("usage: calibration_profile_check vehicle|arm|gripper references.csv");
  const std::string subsystem=argv[1];
  std::ifstream file(argv[2]);if(!file) throw std::invalid_argument("Cannot open profile");
  vi::Identifier vehicle(105.,150.,2.);vi::ModelRetention retention({},false);
  vi::LiveWindow window(1000,.25,4.);vi::HardwareSample sampler;
  auto nominal=default_nominal_vehicle_parameters();
  vi::Parameters truth=Eigen::Map<const vi::Parameters>(nominal.data());
  // Hidden changed coefficients. Preserve mass symmetry and positive inertia.
  for(int i=0;i<10;++i)truth[i]*=1.17;
  truth.tail<12>()*=.83;
  truth[10]=125.;truth[11]=127.;
  auto arm_nominal=default_manipulator_dynamics();
  ai::Sample sample;sample.supported=1;
  for(int j=0;j<3;++j)sample.context[j]=arm_nominal.gravity_vector[j];
  for(int j=0;j<6;++j)sample.context[3+j]=arm_nominal.base_pose[j];
  for(int j=0;j<6;++j)sample.context[9+j]=arm_nominal.world_pose[j];
  Eigen::VectorXd arm_truth(48);
  for(int j=0;j<4;++j) {
    arm_truth[12*j]=arm_nominal.link_masses[j]*1.17;
    for(int k=0;k<3;++k)arm_truth[12*j+1+k]=arm_nominal.link_first_moments[3*j+k]*1.17;
    for(int k=0;k<6;++k)arm_truth[12*j+4+k]=arm_nominal.link_inertias[6*j+k]*1.17;
    arm_truth[12*j+10]=arm_nominal.viscous_friction[j]*.83;
    arm_truth[12*j+11]=arm_nominal.coulomb_friction[j]*1.12;
  }
  ai::Config config;config.gripper=subsystem=="gripper";
  if(config.gripper) config.horizon=300;
  if(!config.gripper)config.horizon=600;
  ai::Identifier arm(config);arm.configure(sample);ai::Window arm_window;
  vi::RetentionResult result;
  std::optional<vi::Window> train,validation;
  std::vector<ai::Row> arm_rows,arm_train,arm_validation;
  std::array<double,6> previous_wrench{};
  std::array<double,5> previous_torque{};
  double last_time=-1.;int steps=0;
  std::string line;
  while(std::getline(file,line)) {
    std::replace(line.begin(),line.end(),',',' ');std::istringstream input(line);
    std::array<double,34> row{};for(double& x:row)if(!(input>>x))throw std::invalid_argument("Malformed profile row");
    const double t=row[0],dt=last_time<0?.02:t-last_time;last_time=t;
    const Eigen::Map<const Eigen::Vector3d> angles(row.data()+4);
    const Eigen::Map<const vi::Vector6> velocity(row.data()+7),acc(row.data()+13);
    if(subsystem=="vehicle") {
      std::array<const double*,integral_bias_SZ_ARG> args{};
      args[0]=&row[3];args[1]=row.data()+4;args[2]=row.data()+7;
      Eigen::Matrix<double,6,27> bias;
      std::array<double*,integral_bias_SZ_RES> output{};output[0]=bias.data();
      std::array<double,integral_bias_SZ_W> work{};
      integral_bias(args.data(),output.data(),nullptr,work.data(),0);
      const vi::Vector6 wrench=vi::inertia_matrix(truth)*acc+bias*truth;
      std::array<double,6> applied{},speeds{};std::array<double,3> orientation{};
      for(int j=0;j<6;++j) {applied[j]=steps?.5*(previous_wrench[j]+wrench[j]):wrench[j];previous_wrench[j]=wrench[j];speeds[j]=velocity[j];}
      for(int j=0;j<3;++j)orientation[j]=angles[j];
      sampler.advance(dt,applied);sampler.observe(row[3],orientation,speeds);
      window.push({sampler.generation,sampler.step,sampler.time,sampler.period,row[3],angles,velocity,Eigen::Map<vi::Vector6>(sampler.wrench.data())});
      if(t<119.9)train=window.snapshot();
      if(t>239.)validation=window.snapshot();
    } else {
      std::array<double,5> q{},v{},tau{};std::array<bool,5> valid{true,true,true,true,true};
      for(int j=0;j<5;++j) {sample.position[j]=row[19+j];sample.velocity[j]=row[24+j];q[j]=row[19+j];v[j]=row[24+j];}
      Eigen::Vector4d acceleration;for(int j=0;j<4;++j)acceleration[j]=row[29+j];
      const Eigen::Vector4d effort=ai::regressor(sample,acceleration)*arm_truth;
      for(int j=0;j<4;++j)tau[j]=effort[j];
      tau[4]=320.*row[33]+380.*v[4]+20.*q[4];
      auto average=tau;for(int j=0;j<5;++j){average[j]=steps?.5*(tau[j]+previous_torque[j]):tau[j];previous_torque[j]=tau[j];}
      sample.advance(dt,q,v,average,valid);
      for(auto r:arm_window.observe(sample)) if((r.axis==4)==config.gripper) {
        if(r.end<120.) arm_train.push_back(r);
        if(r.start>124.) arm_validation.push_back(r);
      }
    }
    ++steps;
  }
  if(subsystem=="vehicle") {
    if(!train || !validation)throw std::runtime_error("Insufficient profile duration");
    auto solve=[&](const auto& a,const auto& b){return vehicle.fit(a,b);};
    result=retention.update(*train,solve);
    result=retention.update(*validation,solve);
    std::cout<<"vehicle rank="<<result.information.rank<<"/"<<result.information.dimensions
             <<" information="<<result.information.minimum<<" accepted="<<result.accepted<<" error="<<result.validation_error<<" "<<result.detail<<std::endl;
    if(!result.valid) return 2;
    std::cout<<"net_weight_error="<<std::abs((result.parameters[10]-result.parameters[11])-(truth[10]-truth[11]))<<std::endl;
  } else {
    // Candidate is fixed before supplying any later validation support.
    std::cout<<"rows training="<<arm_train.size()<<" validation="<<arm_validation.size()<<std::endl;
    arm.observe(arm_train);arm.observe(arm_validation);
    const auto& r=arm.result();
    std::cout<<subsystem<<" rank="<<r.rank<<"/"<<r.dimensions<<" information="<<r.min_information
             <<" accepted="<<r.valid<<" error="<<r.validation_error<<" "<<r.detail<<std::endl;
    if(!r.valid) return 2;
  }
  return 0;
 } catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;return 1;}
}
