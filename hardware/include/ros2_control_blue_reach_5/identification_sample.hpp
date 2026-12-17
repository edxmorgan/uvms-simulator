#pragma once
#include <array>
#include <cmath>

namespace uvms::identification {
inline bool simulation_qualified(bool coupled, bool pwm, double depth,
    const std::array<double,6>& current, const std::array<double,6>& external) {
  if(coupled || pwm || !std::isfinite(depth) || depth<=0) return false;
  for(int i=0;i<6;++i)
    if(!std::isfinite(current[i]) || !std::isfinite(external[i]) ||
       std::abs(current[i])>1e-12 || std::abs(external[i])>1e-12) return false;
  return true;
}

// Shared observation packet: body-NED sensor measurements and applied wrench.
// Hardware uses calibrated transmitted PWM; simulation uses the plant input.
// Accumulate before transport, never from EKF motion or controller references.
struct HardwareSample {
  double generation=0, step=0, time=0, period=0, valid=0, depth=0;
  std::array<double,3> attitude{};
  std::array<double,6> velocity{}, wrench{};
  void reset() {
    ++generation;step=0;valid=0;anchored_=false;elapsed_=0;impulse_.fill(0);
  }
  bool advance(double dt,const std::array<double,6> & applied, bool supported=true) {
    if(!std::isfinite(dt) || dt<=0 || dt>.5) {reset();return false;}
    for(double x:applied)if(!std::isfinite(x)){reset();return false;}
    clock_+=dt;
    if(!supported) {
      if(qualified_) reset();
      qualified_=false;
      return false;
    }
    qualified_=true;
    if(anchored_) {
      elapsed_+=dt;
      for(int i=0;i<6;++i)impulse_[i]+=dt*applied[i];
      if(elapsed_>.5){reset();return false;}
    }
    return true;
  }
  bool observe(double z,const std::array<double,3> & angles,const std::array<double,6> & speeds) {
    if(!std::isfinite(z)){reset();return false;}
    for(double x:angles)if(!std::isfinite(x)){reset();return false;}
    for(double x:speeds)if(!std::isfinite(x)){reset();return false;}
    if(anchored_ && elapsed_<=0)return false;
    depth=z;attitude=angles;velocity=speeds;time=clock_;
    // First packet anchors the interval; LiveWindow does not create a row for it.
    period=anchored_?elapsed_:1e-6;
    for(int i=0;i<6;++i)wrench[i]=anchored_?impulse_[i]/elapsed_:0;
    ++step;valid=1;anchored_=true;elapsed_=0;impulse_.fill(0);
    return true;
  }
 private:
  double clock_=0,elapsed_=0;
  bool anchored_=false,qualified_=true;
  std::array<double,6> impulse_{};
};
}
