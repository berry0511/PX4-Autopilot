#include "../../kty_estimator/HeadingFrames.hpp"
#include <world_magnetic_model/geo_mag_declination.h>
#include <cassert>
#include <cstdio>
int main(){
 auto ok=[](float a,float b){return kty::HeadingFrames::continuousCell(a,b,get_mag_declination_degrees);};
 assert(!ok(-80.f,145.f)&&!ok(NAN,0.f)&&!ok(0.f,181.f)&&ok(48.f,8.f));
 unsigned rejected=0,total=0;
 for(int i=-90;i<90;i+=10)for(int j=-180;j<180;j+=10){
  ++total;bool safe=ok(i+5,j+5);
  float x=get_mag_declination_degrees(i,j),y=get_mag_declination_degrees(i,j+10);
  float w=get_mag_declination_degrees(i+10,j),z=get_mag_declination_degrees(i+10,j+10);
  bool cut=fabsf(x-y)>=180||fabsf(x-z)>=180||fabsf(x-w)>=180||fabsf(z-w)>=180||fabsf(w-y)>=180||fabsf(y-z)>=180;
  assert(safe!=cut);rejected+=!safe;
 }
 printf("PASS %u grid cells, %u excluded; -80/145 raw %.3f -> blocked\n",total,rejected,double(get_mag_declination_degrees(-80,145)));
}
