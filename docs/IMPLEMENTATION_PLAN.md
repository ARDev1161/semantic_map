# Passive Semantic Map core implementation plan

Goal: create a portable, dependency-free C++17 container with explicit
spatial uncertainty and versioned snapshots. See repository README.

1. Define value types for stamped entity declarations, source-scoped
   observations and relations; point/pose, area/volume, weighted cloud
   and bearing, without implicit normalization or inference. Tests pin
   exact round-trip and rejection of malformed/nonfinite inputs.
2. Implement a synchronized store; immutable versioned snapshots share
   their record storage, preserve conflicting observations from distinct
   producers, and permit explicit source-scoped removal. Validate inputs
   before updates; no automatic expiration, association, fusion or TF.
3. Test fresh revision, source collision, immutable previous snapshots,
   weighted clouds, preservation of unknown association, explicit stale
   timestamps and concurrent reader/writer. Build with CMake/CTest, add
   Linux CI and document interfaces. No ROS dependencies in core.
4. Next milestone: ROS 2 messages, adapters and actual Robot Planner
   integration; verify unchanged existing MapAnnotator route before
   enabling. Keep affordance inference in Robot Planner, never here.
