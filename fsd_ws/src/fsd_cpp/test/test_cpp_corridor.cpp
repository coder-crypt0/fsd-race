#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <vector>
#include "algo_extract.hpp"

int main(int argc, char ** argv)
{
  std::vector<P2> cones;
  std::vector<uint8_t> colors;
  for (int i=0;i<72;++i) {
    const double a=2*M_PI*i/72;
    for (int color=0;color<2;++color) {
      const double radius=color==0 ? 18.25 : 21.75;
      cones.push_back({radius*std::cos(a),radius*std::sin(a)});
      colors.push_back(color);
    }
  }
  const auto loop=corridor_loop(cones,colors,1.5,6.0);
  assert(loop && loop->points.size()>100);
  double length=0, winding=0;
  for (size_t i=0;i<loop->points.size();++i) {
    const auto a=loop->points[i], b=loop->points[(i+1)%loop->points.size()];
    assert(dist(a,b)<3.0);
    length+=dist(a,b); winding+=a.x*b.y-a.y*b.x;
  }
  assert(length>120 && length<130 && winding>0); // Blue inside, left of travel.
  std::reverse(cones.begin(),cones.end()); std::reverse(colors.begin(),colors.end());
  assert(corridor_loop(cones,colors,1.5,6.0)); // Independent of landmark insertion order.
  auto missed_cones=cones; auto missed_colors=colors;
  missed_cones.erase(missed_cones.begin(),missed_cones.begin()+8);
  missed_colors.erase(missed_colors.begin(),missed_colors.begin()+8);
  assert(corridor_loop(missed_cones,missed_colors,1.5,6.0)); // Short aligned occlusion gap.
  assert(!corridor_loop(missed_cones,missed_colors,1.5,6.0,.34,3.0)); // Explicit seam limit.
  cones.resize(72); colors.resize(72);
  assert(!corridor_loop(cones,colors,1.5,6.0)); // Half a lap cannot be closed across space.
  std::fill(colors.begin(),colors.end(),0);
  assert(!corridor_loop(cones,colors,1.5,6.0));

  // Two opposing straight sections separated by only 8 m, linked by tight
  // hairpins. The inside blue boundaries are closer than the gate cutoff.
  // A global nearest-neighbour walk can jump between these track arms.
  cones.clear(); colors.clear();
  auto station=[&](double x,double y,double heading) {
    for (int color=0;color<2;++color) {
      const double offset=color==0 ? 1.75 : -1.75;
      cones.push_back({x-offset*std::sin(heading),y+offset*std::cos(heading)});
      colors.push_back(color);
    }
  };
  for (int i=0;i<25;++i) { station(-25+2*i,-4,0); }
  for (int i=0;i<8;++i) {
    const double a=-M_PI/2+M_PI*i/8;
    station(25+4*std::cos(a),4*std::sin(a),a+M_PI/2);
  }
  for (int i=0;i<25;++i) { station(25-2*i,4,M_PI); }
  for (int i=0;i<8;++i) {
    const double a=M_PI/2+M_PI*i/8;
    station(-25+4*std::cos(a),4*std::sin(a),a+M_PI/2);
  }
  const auto hairpin=corridor_loop(cones,colors,1.5,6.0);
  assert(hairpin && hairpin->points.size()>100);
  double hairpin_length=0;
  for (size_t i=0;i<hairpin->points.size();++i) {
    const auto a=hairpin->points[i], b=hairpin->points[(i+1)%hairpin->points.size()];
    assert(dist(a,b)<3.0);
    if (std::abs(a.x)<20) { assert(std::abs(std::abs(a.y)-4)<.1); }
    hairpin_length+=dist(a,b);
  }
  assert(hairpin_length>120 && hairpin_length<130);

  // Optional replay of an actual estimated map, with no simulator ground truth.
  if (argc>1) {
    cones.clear(); colors.clear();
    std::ifstream input(argv[1]); assert(input.good());
    std::string line;
    while (std::getline(input,line)) {
      std::replace(line.begin(),line.end(),',',' ');
      std::istringstream row(line);
      int id,color,observations; double x,y;
      if (row>>id>>color>>x>>y>>observations && color<=1 && observations>=1) {
        cones.push_back({x,y}); colors.push_back(color);
      }
    }
    const auto replay=corridor_loop(cones,colors,1.5,6.0);
    if (!replay) {
      std::printf("Estimated-map replay: %zu cones rejected (incomplete/inconsistent corridor)\n",cones.size());
    } else {
      std::vector<double> widths;
      auto samples=periodic_catmull_rom(smooth_chain(replay->points,1,0.25,true),0.5,replay->widths,&widths);
      std::printf("Estimated-map replay: %zu cones, %zu gates, clearance %.3f m (requires >=0.9 m)\n",
        cones.size(),replay->points.size(),min_clearance(samples,cones));
    }
  }
  std::puts("PASS: connected gates, hairpins, direction, insertion order, bounded seams and incomplete-map rejection");
}
