#ifndef KH_UI_VALIDATION_H
#define KH_UI_VALIDATION_H
#include <cmath>
#include <cstring>
// Reject invalid UI writes before setters can clamp or narrow them.
inline bool validUIConfigNumber(const char* key, double value) {
  if (!key || !std::isfinite(value)) return false;
  struct Range { const char* key; double lo, hi; bool integer; };
  static const Range ranges[] = {
    {"titration_vol",1,100,false},{"correction_factor",.5,2,false},
    {"hcl_molarity",.001,1,false},{"hcl_volume",0,20000,false},
    {"fast_ph",5,7,false},{"endpoint_method",0,1,true},{"min_start_ph",6,9,false},
    {"stab_timeout",500,5000,true},{"mix_delay",500,10000,true},
    {"gran_min_r2",.990,1,false},{"num_washes",1,5,true},{"scavenge",0,1,true},
    {"drop_ul",5,200,false},{"gran_readings",3,50,true},
    {"gran_burst_rpm",80,250,false},{"gran_burst_accel",50000,500000,true},
    {"fast_phase_rpm",10,150,false},{"sample_pump_rpm",20,250,false},
    {"sample_cal_revs",50,2200,true},{"sample_cal_vol",.2,500,false},
    {"fill_brst_n",0,30,true},{"fill_pls_n",0,20,true},{"fast_step_ul",50,2000,true},
    {"meas_temp_c",0,40,false},{"buf_ph4",3,5,false},{"buf_ph7",6,8,false},{"buf_ph10",9,11,false},
    {"slope_hours",24,168,true},{"ph_sensor",0,3,true},{"use_ads1115",0,1,true},
    {"sample_driver_mode",0,2,true},{"titrate_driver_mode",0,2,true},{"sample_spreadcycle",0,1,true},{"titrate_spreadcycle",0,1,true},{"mqtt_port",1,65535,true}
  };
  for (const auto& r : ranges) if (std::strcmp(key,r.key)==0)
    return value>=r.lo && value<=r.hi && (!r.integer || std::floor(value)==value);
  return false;
}
#endif
