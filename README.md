# Semantic Map

A robot-independent spatial and semantic world model for ROS 2 and autonomous task planning.

**Status:** initial architecture and implementation roadmap. No runtime functionality is claimed by this document.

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

## Proposed core model

- **Entity:** stable ID, category (subject or object), type, pose/geometry, typed attributes and lifecycle. People and robots are subjects; physical items, doors and supporting surfaces are objects. Labels are not identities.
- **Observation:** unique ID, modality, source, frame, timestamp, measurement, confidence/uncertainty and optional entity association. Sound can remain an unassociated bearing or spatial event; never invent a sound source identity. Distinguish estimated, observed and simulated provenance.
- **Relation:** typed link between entities or zones (located in, on, contains, adjacent to, member of group), with evidence and validity. Human command context references the associated speaker and group, not all nearby subjects.
- **Geometry layer:** versioned MapAnnotator zone IDs, portal IDs, transform and corresponding occupancy-map revision. Geometry updates do not silently relabel entities.
- **Affordance registry:** declarative type definitions and inherited candidate interactions, such as grasp, support, open, carry and pour. Instance constraints and robot skill capability determine whether an interaction is executable. Recognition or LLM hypotheses are not verified physical properties.
- **Snapshot:** consistent revision, frame and time; query by ID, type, spatial extent and relation. Dynamic observations expire or are invalidated explicitly. Unknown is distinct from false, free or safe.

## Initial implementation scope

1. Portable C++ core with a small dependency footprint; deterministic unit tests independent of ROS 2. Typed geometry references, subjects, objects, spatial observations and relations, immutable revisioned snapshots and explicit validity.
2. ROS 2 adapter for geometry, tracked entities and multisensory observations. Normalize timestamps, frames and provenance. Accept modality-specific inputs via replaceable producers, without embedding camera, lidar or audio algorithms in this repository.
3. Declarative affordance registry and scene-to-planning adapter. Export only supported, observed or explicitly simulated facts with stable IDs. Keep robot kinematics and manipulation/locomotion skills in Robot Planner's robot profile and action performers.
4. Integrate against the actual Robot Planner / PDDL Aggregator interfaces on an isolated branch. Preserve the current map-only input path until compatibility is tested. Verify real PlanSys2 planning and state updates.
5. G1 demonstrator: use explicitly simulated semantic observations for people, speaker, objects and groups; use actual MapAnnotator geometry. Run equivalent scenarios with and without a tray and independently check the generated symbolic facts and physical action results.

No database server, neural recognition stack, raw audio/video archive or full 3D reconstruction is required for the first milestone. Keep sensor payloads in their owning systems and store only the spatial-semantic evidence needed by consumers.
