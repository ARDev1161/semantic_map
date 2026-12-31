#include "semantic_map/store.hpp"
#include <atomic>
#include <iostream>
#include <thread>
using namespace semantic_map;
#define CHECK(x) do { if(!(x)){std::cerr<<"FAIL line "<<__LINE__<<": "<<#x<<"\n";return 1;} }while(0)

SourceRecords camera(unsigned n) {
    SourceRecords b;
    b.source="camera";
    Stamp s{"camera","map","sim",100,200,Provenance::Simulated};
    for(unsigned i=1;i<=n;++i) {
        auto id="p"+std::to_string(i);
        b.entities.push_back({id,EntityKind::Subject,"person","camera",{}});
        b.observations.push_back({id,s,"vision",id,Point{{double(i),0,0},{}},.9,{}});
        b.relations.push_back({id,"located_in",id,"conference",s,.9,{}});
    }
    return b;
}
int main() {
    Store s;
    Stamp audio{"audio","microphone","sim",101,200,Provenance::Observed};
    s.put(Observation{"speech",audio,"sound",std::nullopt,Bearing{.2,.1,.05},.8,{}});
    s.put(GeometryReference{"office",2,"map",{"conference"},{}});
    CHECK(s.replace_source(camera(5))==3);
    auto frozen=s.snapshot();
    CHECK(frozen.entities.size()==5&&frozen.observations.size()==6&&frozen.relations.size()==5);
    CHECK(s.replace_source(camera(4))==4);
    auto now=s.snapshot();
    CHECK(now.entities.size()==4&&now.observations.size()==5&&now.relations.size()==4);
    CHECK(frozen.entities.count("p5")&&frozen.observations.count({"camera","p5"}));
    CHECK(!now.entities.count("p5")&&now.observations.count({"audio","speech"}));
    CHECK(now.geometry.at("office")->map_revision==2);
    CHECK(now.observations.at({"camera","p4"})->stamp.provenance==Provenance::Simulated);
    auto reject=[&](SourceRecords b) {
        const auto rev=s.snapshot().revision;
        try{s.replace_source(std::move(b));return false;}
        catch(const std::invalid_argument&){return s.snapshot().revision==rev;}
    };
    auto bad=camera(3);bad.observations.back().confidence=1.5;CHECK(reject(bad));
    bad=camera(3);bad.relations.back().stamp.source="audio";CHECK(reject(bad));
    bad=camera(3);bad.entities.push_back(bad.entities[0]);CHECK(reject(bad));
    bad=camera(3);bad.entities.back().owner_source="foreign";CHECK(reject(bad));
    s.put(Entity{"p6",EntityKind::Subject,"person","other",{}});
    CHECK(reject(camera(6)));
    CHECK(s.snapshot().entities.size()==5&&s.snapshot().relations.size()==4);
    std::atomic<bool> failed{false};
    std::thread writer([&]{for(unsigned i=0;i<100;i++)s.replace_source(camera((i%2)?4:5));});
    std::thread reader([&]{for(unsigned i=0;i<100;i++){
       auto x=s.snapshot();auto n=x.relations.size();
       if((n!=4&&n!=5)||x.entities.size()!=n+1||x.observations.size()!=n+1)failed=true;
    }});
    writer.join();reader.join();CHECK(!failed);
    s.replace_source(camera(0));
    auto cleared=s.snapshot();
    CHECK(cleared.entities.size()==1&&cleared.observations.size()==1&&cleared.relations.empty());
    CHECK(cleared.geometry.size()==1&&frozen.entities.size()==5);
    std::cout<<"Atomic source replacement, validation rollback, and snapshot isolation passed\n";
}
