#pragma once
#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace semantic_map {
enum class EntityKind { Subject, Object };
enum class Provenance { Observed, Estimated, Simulated, Declared };
enum class WeightSemantics { RelativeWeight, ProbabilityMass, Density };
struct Vec3 { double x{},y{},z{}; };
using Attributes=std::map<std::string,std::variant<bool,std::int64_t,double,std::string>>;
struct Stamp {
    std::string source, frame, clock;
    std::int64_t time_ns{};
    std::optional<std::int64_t> valid_until_ns;
    Provenance provenance{Provenance::Observed};
};
struct Point { Vec3 position; std::optional<std::array<double,9>> covariance; };
struct Pose {
    Vec3 position;
    // Quaternion scalar first; covariance ordering x,y,z,rotation_x,y,z.
    std::array<double,4> quaternion_wxyz{1,0,0,0};
    std::optional<std::array<double,36>> covariance;
};
struct Aabb { Vec3 min,max; };
struct Polygon { std::vector<Vec3> vertices; };
struct WeightedPoint { Vec3 position; double weight{}; };
struct WeightedCloud {
    std::vector<WeightedPoint> points;
    WeightSemantics semantics{WeightSemantics::RelativeWeight};
};
struct Bearing { double azimuth_rad{},elevation_rad{}; std::optional<double> angular_stddev_rad; };
// Distances in metres, angles in radians; monostate means missing spatial data.
using SpatialValue=std::variant<std::monostate,Point,Pose,Aabb,Polygon,WeightedCloud,Bearing>;
struct Entity {
    std::string id;
    EntityKind kind;
    std::string type,owner_source;
    Attributes attributes;
};
struct Observation {
    std::string id;
    Stamp stamp;
    std::string modality;
    std::optional<std::string> entity_id;
    SpatialValue spatial;
    std::optional<double> confidence;
    Attributes attributes;
    // Optional uncertainty of the observation's position, also for
    // regions/clouds; not a replacement for intrinsic pose covariance.
    std::optional<std::array<double,9>> position_covariance = std::nullopt;
};
struct Relation {
    std::string id,predicate,subject_id,target_id;
    Stamp stamp;
    std::optional<double> confidence;
    Attributes attributes;
};
struct GeometryReference {
    std::string map_id;
    std::uint64_t map_revision{};
    std::string frame;
    std::vector<std::string> zone_ids,portal_ids;
};
// A full replacement of records owned by one producer. Relations and
// observations may still reference unresolved identities, exactly as put().
struct SourceRecords {
    std::string source;
    std::vector<Entity> entities;
    std::vector<Observation> observations;
    std::vector<Relation> relations;
};
using SourceKey=std::pair<std::string,std::string>;
struct Snapshot {
    std::uint64_t revision{};
    std::map<std::string,std::shared_ptr<const Entity>> entities;
    std::map<SourceKey,std::shared_ptr<const Observation>> observations;
    std::map<SourceKey,std::shared_ptr<const Relation>> relations;
    std::map<std::string,std::shared_ptr<const GeometryReference>> geometry;
};
// A passive, in-process container. No implicit association or world updates.
// Snapshots copy index entries, not shared record payloads. Records are immutable.
class Store {
public:
    std::uint64_t put(Entity value);
    std::uint64_t put(Observation value);
    std::uint64_t put(Relation value);
    std::uint64_t put(GeometryReference value);
    std::uint64_t replace_source(SourceRecords value);
    bool erase_entity(const std::string& id,const std::string& owner);
    bool erase_observation(const SourceKey& key);
    bool erase_relation(const SourceKey& key);
    bool erase_geometry(const std::string& map_id);
    Snapshot snapshot() const;
private:
    mutable std::shared_mutex mutex_;
    Snapshot current_;
    std::uint64_t next_revision() const;
};
}

