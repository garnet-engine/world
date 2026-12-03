# Garnet World

Terrain authoring, foliage scattering, and deterministic Procedural Content Generation (PCG) graphs for the Garnet engine.

## Features

- **Terrain Authoring (`Garnet::WorldGen::TerrainAsset`, `garnet-terrain-v1`)**:
  - Heightmap grid, normalized multi-layer splat weights, and per-cell hole mask.
  - Bilinear height, smooth surface normal, slope, and splat queries.
  - Distance-based quadtree LOD chunk selection (`#select_chunks`) and `Graphics::Mesh3D` chunk mesh builder (`#build_chunk_mesh`).
  - Invertible brush & sculpting operations (`sculpt_brush`, `smooth_brush`, `flatten_brush`, `terrace_brush`, `paint_splat_brush`, `set_hole_brush`, and droplet `hydraulic_erosion`) returning `TerrainUndoDelta` for exact undo/redo.
- **Foliage Scatter (`Garnet::WorldGen::FoliageScatter`)**:
  - Deterministic seeded scattering over terrain with spatial-hash Poisson-disk minimum spacing, slope/altitude/splat-layer filtering, hole skipping, scale/yaw jitter, and surface normal alignment.
- **Deterministic PCG Graphs (`Garnet::WorldGen::Pcg::Graph`, `garnet-pcg-v1`)**:
  - JSON-serializable DAG of deterministic seeded nodes: `SurfaceSampler`, `GridSampler`, `SplineSampler`, `DensityNoise`, `SlopeAltitudeFilter`, `BoundsExclusion`, `TransformJitter`, `PoissonPrune`, `AttributeFilter`, and `MeshSpawner`.
  - Spawns results directly into a `Garnet::World` via `Pcg.spawn`.

## Usage

```crystal
require "garnet-world"

terrain = Garnet::WorldGen::TerrainAsset.new(33, 33, cell_size: 2.0_f32)
undo = terrain.sculpt_brush(16.0_f32, 16.0_f32, radius: 10.0_f32, delta: 6.0_f32)
terrain.hydraulic_erosion(200, seed: 42_u64)

rule = Garnet::WorldGen::FoliageRule.new("pine_tree", density: 0.25_f32, min_spacing: 2.5_f32, max_slope: 0.6_f32)
trees = Garnet::WorldGen::FoliageScatter.scatter(terrain, rule, seed: 7_u64)
```
