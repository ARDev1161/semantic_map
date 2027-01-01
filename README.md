# Semantic Map

A robot-independent spatial and semantic world model for ROS 2 and autonomous task planning.

**Status:** experimental portable C++17 passive container core. Local build, core tests and installation verified. The separate [Robot Planner transport and PDDL projection](https://github.com/ARDev1161/robot_planner/tree/feature/semantic-map/semantic_map) has been implemented and tested with live ROS 2 Jazzy and the existing aggregator using simulated perception inputs. Real perception integration and continuous physical execution are separate milestones.

## Purpose

Unify geometric map references, subjects (people and robots), objects, and time-stamped multisensory observations in a common coordinate frame. Preserve evidence, uncertainty and freshness rather than treating a recognition hypothesis as a physical fact. Supply a coherent scene snapshot to Robot Planner's PDDL Aggregator without coupling perception to a particular robot morphology or planning domain.

```mermaid
flowchart LR
    L[SLAM / occupancy grid] --> M[MapAnnotator]
    M -->|stable zone and portal geometry| S[Semantic Map]
    V[Vision / object tracking] -->|observations| S
    A[Audition / sound localization] -->|observations| S
    P[Lidar / depth] -->|observations| S
    H[People and robot tracking] -->|observations| S
    S -->|versioned scene snapshot| G[PDDL Aggregator]
    F[Object affordance registry] --> G
    R[Robot capabilities and state] --> G
    G -->|domain and problem| T[Robot Planner / PlanSys2]
    N[Language model] -->|goal and constraints| T
    T --> E[Action performers]
```

MapAnnotator remains authoritative for zone identity, boundaries, centroids and connectivity. SLAM remains authoritative for occupancy; Semantic Map references rather than duplicates the raw raster or point cloud. Nav2 continues to consume navigation maps and sensor streams directly.

## Container boundary and probabilistic spatial data

Semantic Map is strictly a passive container. Producers own all perception, tracking, classification, sensor fusion, source localization, frame transforms and inference. Consumers own interpretation, planning and affordance evaluation. The container provides ingestion, schema validation, storage, revisioned snapshots and retrieval only; it never fabricates a position, identity, relationship, confidence or eligibility for an action. It preserves distinct source observations instead of automatically fusing or overwriting conflicting evidence.

Spatial evidence is not restricted to a single point. Producers may submit a point or pose with covariance; a polygon or 3D volume; a weighted point cloud or discrete spatial probability distribution; or a directional observation (e.g. an audio bearing with angular uncertainty). Each spatial representation identifies its frame, units, timestamp, source and uncertainty semantics. Probability masses and density estimates are distinguished, and weights need not be normalized unless the producer explicitly declares a probability mass distribution. Unknown extent and unknown uncertainty remain explicit. The container does not convert an uncertain observation into a hard occupied/free or action-capability fact.

## Proposed core model

- **Entity:** stable ID, category (subject or object), type, pose/geometry, typed attributes and lifecycle. People and robots are subjects; physical items, doors and supporting surfaces are objects. Labels are not identities.
- **Observation:** unique ID, modality, source, frame, timestamp, measurement, confidence/uncertainty and optional entity association. Sound can remain an unassociated bearing or spatial event; never invent a sound source identity. Distinguish estimated, observed and simulated provenance.
- **Relation:** typed link between entities or zones (located in, on, contains, adjacent to, member of group), with evidence and validity. Human command context references the associated speaker and group, not all nearby subjects.
- **Geometry layer:** versioned MapAnnotator zone IDs, portal IDs, transform and corresponding occupancy-map revision. Geometry updates do not silently relabel entities.
- **Affordance registry:** declarative type definitions and inherited candidate interactions, such as grasp, support, open, carry and pour. Instance constraints and robot skill capability determine whether an interaction is executable. Recognition or LLM hypotheses are not verified physical properties.
- **Snapshot:** consistent revision, frame and time; query by ID, type, spatial extent and relation. Dynamic observations expire or are invalidated explicitly. Unknown is distinct from false, free or safe.

## Initial implementation scope

1. Portable C++ core with a small dependency footprint; deterministic unit tests independent of ROS 2. Typed geometry references, subjects, objects, spatial observations and relations, immutable revisioned snapshots and explicit validity.
2. ROS 2 adapter for geometry, tracked entities and multisensory observations. Preserve producer-supplied timestamps, frames, provenance and spatial uncertainty, with schema validation but no frame conversion or sensor fusion. Accept modality-specific inputs via replaceable producers, without embedding camera, lidar or audio algorithms in this repository.
3. Scene-to-planning adapter in Robot Planner and declarative/open-world affordance registry in Robot Planner's separate module, not in Semantic Map. Export only supported, observed or explicitly simulated facts with stable IDs. Keep robot kinematics and manipulation/locomotion skills in Robot Planner's robot profile and action performers.
4. Integrate against the actual Robot Planner / PDDL Aggregator interfaces on an isolated branch. Preserve the current map-only input path until compatibility is tested. Verify real PlanSys2 planning and state updates.
5. G1 demonstrator: use explicitly simulated semantic observations for people, speaker, objects and groups; use actual MapAnnotator geometry. Run equivalent scenarios with and without a tray and independently check the generated symbolic facts and physical action results.

No database server, neural network, classifier, perception algorithm, inference engine, raw audio/video archive or full 3D reconstruction belongs in the first milestone. Keep sensor payloads in their owning systems and store only the spatial-semantic evidence needed by consumers.

## Core library (development branch)

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
cmake --install build --prefix /path/to/prefix
```

Use `find_package(semantic_map CONFIG REQUIRED)` and link
`semantic_map::semantic_map`. The header is
`<semantic_map/store.hpp>`.

The API uses source-scoped observation and relation keys, explicit
entity owner declarations, immutable record pointers in snapshots,
monotonically increasing container revisions, and explicit erase
operations. Separate producers can keep conflicting hypotheses under
their own keys. Unknown associations and spatial extent are representable
without inventing data. Timestamps, frames, covariance, source confidence,
weighted point clouds (mass, density or relative weight), areas and
bearing uncertainty are preserved. An optional observation-level position covariance also represents uncertainty of a region/cloud position without reducing its spatial extent to a point. No automatic fusion, correction,
transform, entity remapping, deletion of expired observations or
PDDL generation is performed. Consumers must evaluate freshness and
eligibility using their own policies. All distances are in metres, angles
in radians. Covariance validation checks finite entries, nonnegative
diagonals and symmetry, not statistical calibration or positive
semidefiniteness. Source-scoped keys are not an authentication mechanism;
ROS ingress authorization belongs to an adapter. Snapshots copy indexes
but share immutable record payloads; no full sensor raster is stored.

The underlying C++ core was verified on x86_64 Linux, GCC, CMake release
build, 2/2 CTest executables (immutability/conflict/concurrency and spatial
validation). ARM is a portability goal, not yet measured.

### Atomic producer updates

`Store::replace_source(SourceRecords)` atomically replaces the complete
entity/observation/relation contribution owned by one producer. All incoming
records are validated before the current index changes; ownership conflicts
or duplicate IDs reject the entire batch. An empty batch removes that
producer's records without changing geometry references or other producers.
Readers see either the old or the new snapshot, one revision per replacement.
The copied index shares immutable payloads. Transport-level sequences,
expiry scheduling, clock epochs and planning eligibility remain outside this
passive library. The native CTest suite now covers the atomic update,
rollback and concurrent-reader contracts (3/3 locally).
