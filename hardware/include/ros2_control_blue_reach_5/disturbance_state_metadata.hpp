#pragma once
#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>
#include <casadi/casadi.hpp>
#include "hardware_interface/handle.hpp"

namespace ros2_control_blue_reach_5 {
// Metadata for the same posterior as the existing mean/covariance interfaces.
// No observer or independent noise settings: copy the EKF's actual density.
template<std::size_t N> struct DisturbanceStateMetadata {
  double seconds{-1.}, nanoseconds{-1.}, generation{0.};
  double coordinates{N == 6 ? 1. : 2.}; // 1: body FRD; 2: generalized edcb
  std::array<double,N*N> process_covariance;
  DisturbanceStateMetadata() { reset(); }
  void reset() {
    seconds=nanoseconds=-1.; ++generation;
    process_covariance.fill(std::numeric_limits<double>::quiet_NaN());
  }
  void update(int64_t epoch_ns, const casadi::DM &density, int offset) {
    seconds=epoch_ns >= 0 ? double(epoch_ns/1000000000LL) : -1.;
    nanoseconds=epoch_ns >= 0 ? double(epoch_ns%1000000000LL) : -1.;
    for(std::size_t i=0;i<N;++i) for(std::size_t j=0;j<N;++j)
      process_covariance[N*i+j]=double(density(offset+i,offset+j));
  }
  void export_interfaces(const std::string &group,
                        std::vector<hardware_interface::StateInterface> &out) {
    auto add=[&](const std::string &key,double *value) {
      out.emplace_back(group,"estimated_disturbance."+key,value);
    };
    add("posterior_time.sec",&seconds); add("posterior_time.nanosec",&nanoseconds);
    add("generation",&generation); add("coordinates",&coordinates);
    for(std::size_t i=0;i<N;++i) for(std::size_t j=0;j<N;++j)
      add("process_covariance."+std::to_string(i)+"."+std::to_string(j),
          &process_covariance[N*i+j]);
  }
};
}
