#include "semantic_map/store.hpp"
#include <atomic>
#include <cmath>
#include <iostream>
#include <thread>
using namespace semantic_map;
#define CHECK(expr) do { if(!(expr)) { std::cerr << "FAIL line " << __LINE__ << ": " << #expr << "\n"; return 1; } } while(0)
int main() {
    Store store;
    CHECK(store.snapshot().revision==0);
    Entity e{"person_1",EntityKind::Subject,"person","tracker",{}};
    CHECK(store.put(e)==1);
    Entity obj{"mug_1",EntityKind::Object,"mug","vision",{}};
    CHECK(store.put(obj)==2);
    Stamp cam{"camera","map","sim",100,200,Provenance::Observed};
    Observation point{"obs1",cam,"vision",std::string("person_1"),Point{{1,2,3},{}},.8,{}};
    CHECK(store.put(point)==3);
    Stamp audio{"audio","microphone","sim",100,150,Provenance::Simulated};
    WeightedCloud cloud{{{{1,2,0},0.8},{{1,3,0},0.2}},WeightSemantics::ProbabilityMass};
    Observation sound{"obs1",audio,"sound",std::nullopt,cloud,std::nullopt,{}};
    CHECK(store.put(sound)==4);
    auto first=store.snapshot();
    CHECK(first.observations.size()==2);
    CHECK(first.entities.size()==2);
    auto c=std::get<WeightedCloud>(first.observations.at({"audio","obs1"})->spatial);
    CHECK(c.points.size()==2&&std::abs(c.points[1].weight-.2)<1e-12);
    CHECK(!first.observations.at({"audio","obs1"})->entity_id);
    CHECK(first.observations.at({"audio","obs1"})->stamp.frame=="microphone");
    CHECK(first.observations.at({"audio","obs1"})->stamp.valid_until_ns==150);
    // Conflicting visual source record must not overwrite the audio record or fuse them.
    point.spatial=Point{{4,5,6},{}};
    CHECK(store.put(point)==5);
    CHECK(std::get<Point>(first.observations.at({"camera","obs1"})->spatial).position.x==1);
    CHECK(std::get<Point>(store.snapshot().observations.at({"camera","obs1"})->spatial).position.x==4);
    CHECK(store.snapshot().observations.size()==2);
    Observation bad=point;bad.confidence=1.5;
    bool rejected=false;try{store.put(bad);}catch(const std::invalid_argument&){rejected=true;}
    CHECK(rejected&&store.snapshot().revision==5);
    bad=point;bad.spatial=WeightedCloud{{{{1,2,0},.2},{{3,2,0},.2}},WeightSemantics::ProbabilityMass};
    rejected=false;try{store.put(bad);}catch(const std::invalid_argument&){rejected=true;}
    CHECK(rejected&&store.snapshot().revision==5);
    bad=point;bad.spatial=Point{{NAN,2,3},{}};
    rejected=false;try{store.put(bad);}catch(const std::invalid_argument&){rejected=true;}
    CHECK(rejected&&store.snapshot().revision==5);
    bad=point;bad.stamp.frame="";
    rejected=false;try{store.put(bad);}catch(const std::invalid_argument&){rejected=true;}
    CHECK(rejected&&store.snapshot().revision==5);
    Relation rel{"group","member_of","person_1","group_A",cam,{},{}};
    CHECK(store.put(rel)==6);
    CHECK(store.snapshot().relations.at({"camera","group"})->target_id=="group_A");
    CHECK(store.erase_observation({"camera","obs1"}));
    CHECK(store.snapshot().revision==7&&store.snapshot().observations.size()==1);
    CHECK(!store.erase_observation({"camera","obs1"}));
    CHECK(store.snapshot().revision==7&&first.observations.size()==2);
    // Geometry references do not infer a relation or duplicate a raster.
    GeometryReference geometry{"office",42,"map",{"zone_1","zone_2"},{"portal_1"}};
    CHECK(store.put(geometry)==8);
    CHECK(store.snapshot().geometry.at("office")->map_revision==42);
    Observation area{"area",cam,"lidar",std::string("unresolved"),Aabb{{0,0,0},{1,1,2}},std::nullopt,{}};
    CHECK(store.put(area)==9);
    Observation angle{"bearing",audio,"sound",std::nullopt,Bearing{.2,-.1,.05},std::nullopt,{}};
    CHECK(store.put(angle)==10);
    CHECK(std::get<Bearing>(store.snapshot().observations.at({"audio","bearing"})->spatial).azimuth_rad==.2);
    Observation pose{"pose",cam,"vision",std::string("mug_1"),Pose{{1,2,3},{1,0,0,0},{}},std::nullopt,{}};
    CHECK(store.put(pose)==11);
    Observation poly{"poly",cam,"lidar",std::nullopt,Polygon{{{0,0,0},{1,0,0},{1,1,0}}},std::nullopt,{}};
    CHECK(store.put(poly)==12);
    auto snapshot=store.snapshot();
    CHECK(snapshot.observations.at({"camera","area"})->entity_id==std::string("unresolved"));
    auto foreign=obj;foreign.owner_source="other";rejected=false;
    try{store.put(foreign);}catch(const std::invalid_argument&){rejected=true;}
    CHECK(rejected&&store.snapshot().revision==12);
    std::atomic<bool> failed{false};
    std::thread writer([&] { for(int n=0;n<100;++n){auto x=point;x.id="new"+std::to_string(n);store.put(std::move(x));}});
    std::thread reader([&] {for(int n=0;n<100;++n){auto s=store.snapshot();if(s.revision<12||!s.entities.count("person_1"))failed=true;}});
    writer.join();reader.join();
    CHECK(!failed&&store.snapshot().revision==112&&snapshot.revision==12);
    std::cout<<"SemanticMap passive contract tests passed\n";return 0;
}
