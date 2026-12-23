# libcbedsim

`libcbedsim` is a C11 movement simulator for Minecraft Bedrock. It is a C port of [bedsim-go](https://github.com/oomph-ac/bedsim), adapted for Echidna and updated for Bedrock v26.71

## How it works

The caller supplies the current player state and tick input, then calls `bedsim_simulate` once per tick. The simulator updates the movement state and returns the predicted position, velocity, collisions, and whether the configured correction thresholds were exceeded.

World data comes from callbacks in `bedsim_world_provider_t`: block IDs, collision boxes, loaded chunks, liquid state, effects, and equipment. This lets the game or host provide its own world representation. Collision boxes returned for a block are local to that block; the simulator translates them into world coordinates.

The public API is in `include/bedsim.h`. `bedsim_state_init_default` and `bedsim_options_init_default` initialize the state and simulation options. Build the standalone library and its unit tests with CMake:

## Difference from bedsim-go

Both libraries simulate Bedrock movement using the same general model. `bedsim-go` is a Go library designed around Go provider interfaces and integration with Go server ecosystems such as Dragonfly. `libcbedsim` exposes C structs and function-pointer callbacks instead, builds as a standalone C11 static library, and has no Go runtime or Dragonfly dependency. This makes it suitable for direct integration into Echidna's native client code. Its API is not source-compatible with the Go library, and this port is maintained against Echidna's Bedrock target version.

> [!IMPORTANT]
> Simulation accuracy depends on the host supplying correct world, collision, liquid, and player data. Missing or incomplete callbacks can change the predicted movement, so authoritative integrations should validate their adapter against the games behavior.
