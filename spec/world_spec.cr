require "spec"
require "../src/garnet-world"

describe "Garnet::WorldGen Terrain, Foliage, and PCG (W3)" do
  it "sculpts, paints splats, carves holes, erodes, and undoes/redoes bit-for-bit" do
    terrain = Garnet::WorldGen::TerrainAsset.new(33, 33, cell_size: 1_f32)
    initial_heights = terrain.heights.dup
    initial_splats = terrain.splats.dup

    undo_sculpt = terrain.sculpt_brush(16_f32, 16_f32, 8_f32, 10_f32)
    terrain.height_at(16_f32, 16_f32).should be_close(10_f32, 1e-4_f32)
    terrain.slope_at(12_f32, 16_f32).should be > 0.1_f32

    redo_sculpt = undo_sculpt.apply_inverse(terrain)
    terrain.heights.should eq(initial_heights)
    redo_sculpt.apply_inverse(terrain)
    terrain.height_at(16_f32, 16_f32).should be_close(10_f32, 1e-4_f32)

    undo_smooth = terrain.smooth_brush(16_f32, 16_f32, 6_f32, 0.5_f32, 2)
    terrain.height_at(16_f32, 16_f32).should be < 10_f32
    undo_smooth.apply_inverse(terrain)
    terrain.height_at(16_f32, 16_f32).should be_close(10_f32, 1e-4_f32)

    terrain.terrace_brush(16_f32, 16_f32, 6_f32, 2_f32, 1_f32)
    terrain.flatten_brush(16_f32, 16_f32, 2_f32, 4_f32, 1_f32)
    terrain.height_at(16_f32, 16_f32).should be_close(4_f32, 1e-4_f32)

    undo_splat = terrain.paint_splat_brush(16_f32, 16_f32, 6_f32, 1, 1_f32)
    weights = terrain.splat_weights_at(16_f32, 16_f32)
    weights[1].should be_close(1_f32, 1e-4_f32)
    weights.sum.should be_close(1_f32, 1e-4_f32)
    undo_splat.apply_inverse(terrain)
    terrain.splats.should eq(initial_splats)

    undo_hole = terrain.set_hole_brush(8_f32, 8_f32, 2_f32, true)
    terrain.hole_at?(8_f32, 8_f32).should be_true
    undo_hole.apply_inverse(terrain)
    terrain.hole_at?(8_f32, 8_f32).should be_false

    # Hydraulic erosion modifies terrain and is invertible
    before_erosion = terrain.heights.dup
    undo_erode = terrain.hydraulic_erosion(150, seed: 42_u64)
    terrain.heights.should_not eq(before_erosion)
    undo_erode.apply_inverse(terrain)
    terrain.heights.should eq(before_erosion)

    # JSON round-trip
    restored = Garnet::WorldGen::TerrainAsset.from_json(terrain.to_json)
    restored.width.should eq(33)
    restored.heights.should eq(terrain.heights)
  end

  it "selects distance-based LOD chunks and builds hole-aware Mesh3D geometry" do
    terrain = Garnet::WorldGen::TerrainAsset.new(33, 33, cell_size: 2_f32)
    terrain.sculpt_brush(10_f32, 10_f32, 8_f32, 5_f32)
    terrain.set_hole_brush(5_f32, 5_f32, 2_f32, true)

    chunks = terrain.select_chunks(Garnet::Math::Vec3.new(4_f32, 5_f32, 4_f32),
      chunk_size: 16, max_lod: 2, lod_distance: 25_f32)
    chunks.size.should eq(4)
    chunks.first.lod.should eq(0)
    chunks.last.lod.should be > 0

    fine_mesh = terrain.build_chunk_mesh(chunks.first)
    coarse_mesh = terrain.build_chunk_mesh(chunks.last)
    coarse_no_skirt = terrain.build_chunk_mesh(chunks.last, skirt_depth: 0_f32)
    fine_mesh.indices.size.should be > coarse_mesh.indices.size
    # Hole cells reduced the fine chunk's triangle count below 16*16*6 = 1536
    fine_mesh.indices.size.should be < 16 * 16 * 6
    # Coarse chunk (lod > 0) automatically emits perimeter skirts to close LOD seams
    coarse_mesh.vertex_count.should be > coarse_no_skirt.vertex_count
    coarse_mesh.indices.size.should be > coarse_no_skirt.indices.size
    coarse_mesh.bounds.minimum.y.should be < coarse_no_skirt.bounds.minimum.y
    # Fine chunk (lod == 0) has no skirt by default, but supports explicit skirt_depth
    fine_with_skirt = terrain.build_chunk_mesh(chunks.first, skirt_depth: 2.5_f32)
    fine_with_skirt.bounds.minimum.y.should be_close(fine_mesh.bounds.minimum.y - 2.5_f32, 1e-4_f32)
  end

  it "scatters foliage deterministically respecting spacing, holes, slope, and splat layers" do
    terrain = Garnet::WorldGen::TerrainAsset.new(33, 33, cell_size: 1_f32)
    terrain.paint_splat_brush(16_f32, 16_f32, 10_f32, 1, 1_f32) # rock patch
    terrain.set_hole_brush(16_f32, 16_f32, 2_f32, true)

    rule = Garnet::WorldGen::FoliageRule.new(
      "boulder",
      density: 1.5_f32,
      min_spacing: 2_f32,
      max_slope: 0.8_f32,
      splat_layer: 1,
      min_splat_weight: 0.4_f32
    )
    run_a = Garnet::WorldGen::FoliageScatter.scatter(terrain, rule, seed: 99_u64)
    run_b = Garnet::WorldGen::FoliageScatter.scatter(terrain, rule, seed: 99_u64)

    run_a.should eq(run_b)
    run_a.should_not be_empty
    run_a.each_with_index do |inst, idx|
      terrain.hole_at?(inst.position.x, inst.position.z).should be_false
      terrain.splat_weights_at(inst.position.x, inst.position.z)[1].should be >= 0.4_f32
      ((idx + 1)...run_a.size).each do |other_idx|
        other = run_a[other_idx]
        dx = inst.position.x - other.position.x
        dz = inst.position.z - other.position.z
        (dx * dx + dz * dz).should be >= 4_f32 - 1e-3_f32
      end
    end
  end

  it "evaluates deterministic PCG graphs, serializes JSON, and spawns ECS entities" do
    terrain = Garnet::WorldGen::TerrainAsset.new(33, 33, cell_size: 1_f32)
    terrain.sculpt_brush(16_f32, 16_f32, 10_f32, 6_f32)

    graph = Garnet::WorldGen::Pcg::Graph.new(seed: 1234_u64, output_node: "spawn")
    graph.add_node(Garnet::WorldGen::Pcg::Node.new(
      "grid", Garnet::WorldGen::Pcg::NodeKind::GridSampler,
      params: {"min_x" => 2.0, "max_x" => 30.0, "min_z" => 2.0, "max_z" => 30.0, "step" => 2.0}
    ))
    graph.add_node(Garnet::WorldGen::Pcg::Node.new(
      "noise", Garnet::WorldGen::Pcg::NodeKind::DensityNoise,
      inputs: ["grid"],
      params: {"frequency" => 0.15, "threshold" => 0.25}
    ))
    graph.add_node(Garnet::WorldGen::Pcg::Node.new(
      "exclude", Garnet::WorldGen::Pcg::NodeKind::BoundsExclusion,
      inputs: ["noise"]
    ))
    graph.add_node(Garnet::WorldGen::Pcg::Node.new(
      "jitter", Garnet::WorldGen::Pcg::NodeKind::TransformJitter,
      inputs: ["exclude"],
      params: {"position_jitter" => 0.4, "scale_min" => 0.9, "scale_max" => 1.2}
    ))
    graph.add_node(Garnet::WorldGen::Pcg::Node.new(
      "prune", Garnet::WorldGen::Pcg::NodeKind::PoissonPrune,
      inputs: ["jitter"],
      params: {"min_distance" => 2.5}
    ))
    graph.add_node(Garnet::WorldGen::Pcg::Node.new(
      "spawn", Garnet::WorldGen::Pcg::NodeKind::MeshSpawner,
      inputs: ["prune"],
      string_params: {"asset_id" => "prop.pine"}
    ))

    exclusion = Garnet::Math::Bounds3D.new(
      Garnet::Math::Vec3.new(12_f32, -10_f32, 12_f32),
      Garnet::Math::Vec3.new(20_f32, 20_f32, 20_f32)
    )
    points_a = graph.evaluate(terrain: terrain, exclusions: [exclusion])
    restored = Garnet::WorldGen::Pcg::Graph.from_json(graph.to_json)
    points_b = restored.evaluate(terrain: terrain, exclusions: [exclusion])

    points_a.should eq(points_b)
    points_a.should_not be_empty
    points_a.all? { |point| point.asset_id == "prop.pine" }.should be_true
    # None fall inside the un-jittered exclusion box (jitter <= 0.4, so check inner core 13..19)
    points_a.any? { |point| point.position.x > 13_f32 && point.position.x < 19_f32 && point.position.z > 13_f32 && point.position.z < 19_f32 }.should be_false

    world = Garnet::World.new
    entities = Garnet::WorldGen::Pcg.spawn(world, points_a)
    entities.size.should eq(points_a.size)
    entities.first[Garnet::WorldGen::Pcg::PlacedComponent].asset_id.should eq("prop.pine")
  end
end
