#include "semantic_map/store.hpp"
#include <iostream>
#include <limits>
using namespace semantic_map;
#define CHECK(x) do { if(!(x)){std::cerr<<"FAIL line "<<__LINE__<<": "<<#x<<"\n";return 1;} }while(0)
int main(){
 Store s;
 Stamp src{"lidar","map","ros_sim",20,40,Provenance::Observed};
 auto fail=[&](Observation o){
   const auto rev=s.snapshot().revision;
   try{s.put(std::move(o));return false;}catch(const std::invalid_argument&){return s.snapshot().revision==rev;}
 };
 std::array<double,9> cov{.1,.01,0,.01,.2,0,0,0,.3};
 Observation p{"p",src,"lidar",std::nullopt,Point{{2,4,6},cov},.25,{}};
 CHECK(s.put(p)==1);
 const auto snap=s.snapshot();
 CHECK(std::get<Point>(snap.observations.at({"lidar","p"})->spatial).covariance==cov);
 CHECK(!snap.observations.at({"lidar","p"})->entity_id);
 CHECK(snap.observations.at({"lidar","p"})->confidence==.25);
 auto bad=p;bad.stamp.valid_until_ns=19;CHECK(fail(bad));
 bad=p;bad.spatial=Pose{{1,2,3},{2,0,0,0},{}};CHECK(fail(bad));
 bad=p;bad.spatial=Aabb{{1,0,0},{0,1,1}};CHECK(fail(bad));
 bad=p;bad.spatial=Polygon{{{0,0,0},{1,1,1}}};CHECK(fail(bad));
 bad=p;auto badcov=cov;badcov[1]=.1;bad.spatial=Point{{0,0,0},badcov};CHECK(fail(bad));
 bad=p;bad.spatial=Bearing{1,2,-.1};CHECK(fail(bad));
 bad=p;bad.spatial=WeightedCloud{{{{0,0,0},-1}},WeightSemantics::Density};CHECK(fail(bad));
 bad=p;bad.attributes["length"]=std::numeric_limits<double>::infinity();CHECK(fail(bad));
 Observation relative{"r",src,"audio",std::nullopt,WeightedCloud{{{{0,0,0},2.},{{1,1,1},4.}},WeightSemantics::RelativeWeight},std::nullopt,{}};
 CHECK(s.put(relative)==2);
 CHECK(std::get<WeightedCloud>(s.snapshot().observations.at({"lidar","r"})->spatial).points[1].weight==4.);
 Observation unknown{"unknown",src,"object",std::nullopt,std::monostate{},std::nullopt,{}};
 CHECK(s.put(unknown)==3);
 CHECK(std::holds_alternative<std::monostate>(s.snapshot().observations.at({"lidar","unknown"})->spatial));
 CHECK(!s.erase_entity("missing","wrong"));
 CHECK(s.snapshot().revision==3);
 Observation region{"region",src,"lidar",std::nullopt,Aabb{{0,0,0},{1,1,1}},.8,{}};
 region.position_covariance=cov;
 CHECK(s.put(region)==4);
 CHECK(s.snapshot().observations.at({"lidar","region"})->position_covariance==cov);
 region.position_covariance=badcov;CHECK(fail(region));
 std::cout<<"Uncertainty, validity and explicit unknown tests passed\n";
}

