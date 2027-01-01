#include "semantic_map/store.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <type_traits>

namespace semantic_map {
namespace {
void require(bool condition,const char* message) {
    if(!condition)throw std::invalid_argument(message);
}
void id(const std::string& value){require(!value.empty(),"empty identity or metadata");}
bool finite(double n){return std::isfinite(n);}
void vec(Vec3 p){require(finite(p.x)&&finite(p.y)&&finite(p.z),"nonfinite coordinates");}
void confidence(const std::optional<double>& n){if(n)require(finite(*n)&&*n>=0&&*n<=1,"invalid confidence");}
void attributes(const Attributes& a){for(const auto& [key,value]:a){id(key);if(auto p=std::get_if<double>(&value))require(finite(*p),"nonfinite attribute");}}
void stamp(const Stamp& s){
    id(s.source);id(s.frame);id(s.clock);
    if(s.valid_until_ns)require(*s.valid_until_ns>=s.time_ns,"invalid validity interval");
    require(s.provenance==Provenance::Observed||s.provenance==Provenance::Estimated||
            s.provenance==Provenance::Simulated||s.provenance==Provenance::Declared,"invalid provenance");
}
template<std::size_t N>
void covariance(const std::optional<std::array<double,N*N>>& c){
    if(!c)return;
    for(std::size_t i=0;i<N;++i){
        require((*c)[i*N+i]>=0&&finite((*c)[i*N+i]),"invalid covariance diagonal");
        for(std::size_t j=0;j<N;++j){
            auto a=(*c)[i*N+j],b=(*c)[j*N+i];
            require(finite(a)&&finite(b)&&std::abs(a-b)<=1e-9*std::max(1.,std::max(std::abs(a),std::abs(b))),"invalid covariance symmetry");
        }
    }
}
void spatial(const SpatialValue& value){
    std::visit([](const auto& s){
        using T=std::decay_t<decltype(s)>;
        if constexpr(std::is_same_v<T,Point>){vec(s.position);covariance<3>(s.covariance);}
        else if constexpr(std::is_same_v<T,Pose>){
            vec(s.position);double norm=0;for(double q:s.quaternion_wxyz){require(finite(q),"nonfinite quaternion");norm+=q*q;}
            require(std::abs(norm-1.)<=1e-6,"nonunit quaternion");covariance<6>(s.covariance);
        }
        else if constexpr(std::is_same_v<T,Aabb>){
            vec(s.min);vec(s.max);
            require(s.min.x<=s.max.x&&s.min.y<=s.max.y&&s.min.z<=s.max.z,"invalid volume bounds");
        }
        else if constexpr(std::is_same_v<T,Polygon>){
            require(s.vertices.size()>=3,"area needs at least three vertices");for(auto v:s.vertices)vec(v);
        }
        else if constexpr(std::is_same_v<T,WeightedCloud>){
            require(!s.points.empty(),"empty weighted cloud");
            require(s.semantics==WeightSemantics::RelativeWeight||s.semantics==WeightSemantics::ProbabilityMass||
                    s.semantics==WeightSemantics::Density,"invalid weight semantics");
            long double sum=0;
            for(const auto& p:s.points){
                vec(p.position);require(finite(p.weight)&&p.weight>=0,"invalid cloud weight");
                if(s.semantics==WeightSemantics::ProbabilityMass)require(p.weight<=1,"probability weight exceeds one");
                sum+=p.weight;
            }
            if(s.semantics==WeightSemantics::ProbabilityMass)
                require(std::abs(sum-1.L)<=1e-6L,"probability masses must sum to one");
        }
        else if constexpr(std::is_same_v<T,Bearing>){
            require(finite(s.azimuth_rad)&&finite(s.elevation_rad),"invalid bearing");
            if(s.angular_stddev_rad)require(finite(*s.angular_stddev_rad)&&*s.angular_stddev_rad>=0,"invalid angular uncertainty");
        }
    },value);
}
void identities(const std::vector<std::string>& values){
    std::set<std::string> seen;
    for(const auto& v:values){id(v);require(seen.insert(v).second,"duplicate geometry reference");}
}
void validate(const Entity& v){
    id(v.id);id(v.type);id(v.owner_source);attributes(v.attributes);
    require(v.kind==EntityKind::Subject||v.kind==EntityKind::Object,"invalid entity kind");
}
void validate(const Observation& v){
    id(v.id);stamp(v.stamp);id(v.modality);if(v.entity_id)id(*v.entity_id);
    confidence(v.confidence);spatial(v.spatial);attributes(v.attributes);covariance<3>(v.position_covariance);
}
void validate(const Relation& v){
    id(v.id);id(v.predicate);id(v.subject_id);id(v.target_id);
    stamp(v.stamp);confidence(v.confidence);attributes(v.attributes);
}
template<typename Map,typename Key>
bool erase_record(Map& map,const Key& k,std::uint64_t& revision){
    auto it=map.find(k);if(it==map.end())return false;
    if(revision==std::numeric_limits<std::uint64_t>::max())throw std::overflow_error("snapshot revision exhausted");
    map.erase(it);++revision;return true;
}
}
std::uint64_t Store::next_revision() const{
    if(current_.revision==std::numeric_limits<std::uint64_t>::max())throw std::overflow_error("snapshot revision exhausted");
    return current_.revision+1;
}
std::uint64_t Store::put(Entity v){
    validate(v);
    auto key=v.id;auto value=std::make_shared<const Entity>(std::move(v));
    std::unique_lock lock(mutex_);
    auto it=current_.entities.find(key);
    require(it==current_.entities.end()||it->second->owner_source==value->owner_source,"entity belongs to another producer");
    auto rev=next_revision();current_.entities.insert_or_assign(std::move(key),std::move(value));current_.revision=rev;return rev;
}
std::uint64_t Store::put(Observation v){
    validate(v);
    SourceKey key{v.stamp.source,v.id};auto value=std::make_shared<const Observation>(std::move(v));
    std::unique_lock lock(mutex_);auto rev=next_revision();
    current_.observations.insert_or_assign(std::move(key),std::move(value));current_.revision=rev;return rev;
}
std::uint64_t Store::put(Relation v){
    validate(v);
    SourceKey key{v.stamp.source,v.id};auto value=std::make_shared<const Relation>(std::move(v));
    std::unique_lock lock(mutex_);auto rev=next_revision();
    current_.relations.insert_or_assign(std::move(key),std::move(value));current_.revision=rev;return rev;
}
std::uint64_t Store::put(GeometryReference v){
    id(v.map_id);id(v.frame);identities(v.zone_ids);identities(v.portal_ids);
    auto key=v.map_id;auto value=std::make_shared<const GeometryReference>(std::move(v));
    std::unique_lock lock(mutex_);auto rev=next_revision();
    current_.geometry.insert_or_assign(std::move(key),std::move(value));current_.revision=rev;return rev;
}
std::uint64_t Store::replace_source(SourceRecords v){
    id(v.source);
    Snapshot staged;
    // Build and validate all incoming records before acquiring the write lock.
    // No payload is copied into a second store; the shared values move into
    // the new index. A failed record leaves the current snapshot unchanged.
    for(auto& e:v.entities){
        validate(e);
        require(e.owner_source==v.source,"entity is not owned by source");
        auto key=e.id;
        require(staged.entities.emplace(std::move(key),std::make_shared<const Entity>(std::move(e))).second,
            "duplicate entity in source batch");
    }
    for(auto& o:v.observations){
        validate(o);
        require(o.stamp.source==v.source,"observation is not owned by source");
        SourceKey key{v.source,o.id};
        require(staged.observations.emplace(std::move(key),std::make_shared<const Observation>(std::move(o))).second,
            "duplicate observation in source batch");
    }
    for(auto& r:v.relations){
        validate(r);
        require(r.stamp.source==v.source,"relation is not owned by source");
        SourceKey key{v.source,r.id};
        require(staged.relations.emplace(std::move(key),std::make_shared<const Relation>(std::move(r))).second,
            "duplicate relation in source batch");
    }
    std::unique_lock lock(mutex_);
    for(const auto& [key,value]:staged.entities){
        auto it=current_.entities.find(key);
        require(it==current_.entities.end()||it->second->owner_source==v.source,
            "entity belongs to another producer");
    }
    auto rev=next_revision();
    // Allocate the next index before replacing the old one for strong
    // exception safety. Shared immutable record payloads are not cloned.
    Snapshot next=current_;
    for(auto it=next.entities.begin();it!=next.entities.end();)
        if(it->second->owner_source==v.source)it=next.entities.erase(it);else ++it;
    for(auto it=next.observations.lower_bound({v.source,""});
        it!=next.observations.end()&&it->first.first==v.source;)
        it=next.observations.erase(it);
    for(auto it=next.relations.lower_bound({v.source,""});
        it!=next.relations.end()&&it->first.first==v.source;)
        it=next.relations.erase(it);
    next.entities.merge(staged.entities);
    next.observations.merge(staged.observations);
    next.relations.merge(staged.relations);
    next.revision=rev;
    current_=std::move(next);
    return rev;
}
bool Store::erase_entity(const std::string& id,const std::string& owner){
    std::unique_lock lock(mutex_);auto it=current_.entities.find(id);
    if(it==current_.entities.end()||it->second->owner_source!=owner)return false;
    return erase_record(current_.entities,id,current_.revision);
}
bool Store::erase_observation(const SourceKey& key){std::unique_lock lock(mutex_);return erase_record(current_.observations,key,current_.revision);}
bool Store::erase_relation(const SourceKey& key){std::unique_lock lock(mutex_);return erase_record(current_.relations,key,current_.revision);}
bool Store::erase_geometry(const std::string& key){std::unique_lock lock(mutex_);return erase_record(current_.geometry,key,current_.revision);}
Snapshot Store::snapshot()const{std::shared_lock lock(mutex_);return current_;}
}

