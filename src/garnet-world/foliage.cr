require "./terrain"

module Garnet::WorldGen
  # Single placed foliage instance produced by `FoliageScatter`.
  record FoliageInstance,
    position : Garnet::Math::Vec3,
    rotation_y : Float32,
    normal : Garnet::Math::Vec3,
    scale : Float32,
    asset_id : String

  # Authoring rules for deterministic foliage scattering over a `TerrainAsset`.
  struct FoliageRule
    getter asset_id : String
    getter density : Float32
    getter min_spacing : Float32
    getter min_slope : Float32
    getter max_slope : Float32
    getter min_altitude : Float32
    getter max_altitude : Float32
    getter splat_layer : Int32?
    getter min_splat_weight : Float32
    getter scale_min : Float32
    getter scale_max : Float32
    getter? align_to_normal : Bool

    def initialize(
      @asset_id : String,
      *,
      @density : Float32 = 0.2_f32,
      @min_spacing : Float32 = 1.5_f32,
      @min_slope : Float32 = 0_f32,
      @max_slope : Float32 = 0.7_f32,
      @min_altitude : Float32 = -Float32::INFINITY,
      @max_altitude : Float32 = Float32::INFINITY,
      @splat_layer : Int32? = nil,
      @min_splat_weight : Float32 = 0.5_f32,
      @scale_min : Float32 = 0.85_f32,
      @scale_max : Float32 = 1.15_f32,
      @align_to_normal : Bool = true,
    )
      raise ArgumentError.new("FoliageRule density must be nonnegative") if @density < 0_f32
      raise ArgumentError.new("FoliageRule min_spacing must be nonnegative") if @min_spacing < 0_f32
      raise ArgumentError.new("FoliageRule scale_max must be >= scale_min") if @scale_max < @scale_min
    end
  end

  # Deterministic SplitMix64 + spatial-hash Poisson-disk foliage scatterer.
  module FoliageScatter
    def self.scatter(terrain : TerrainAsset, rule : FoliageRule, *,
                     seed : UInt64 = 1_u64,
                     region : Garnet::Math::Bounds3D? = nil) : Array(FoliageInstance)
      min_x, max_x, min_z, max_z = scatter_extents(terrain, region)
      area = (max_x - min_x) * (max_z - min_z)
      return [] of FoliageInstance if area <= 0_f32 || rule.density <= 0_f32

      attempts = (area * rule.density).ceil.to_i
      cell = {rule.min_spacing, 0.25_f32}.max
      grid = {} of Tuple(Int32, Int32) => Array(Tuple(Float32, Float32))
      spacing_sq = rule.min_spacing * rule.min_spacing
      instances = [] of FoliageInstance
      state = seed == 0_u64 ? 0x243f6a8885a308d3_u64 : seed

      attempts.times do
        state, rx = rand_f32(state)
        state, rz = rand_f32(state)
        state, ryaw = rand_f32(state)
        state, rscale = rand_f32(state)

        wx = min_x + rx * (max_x - min_x)
        wz = min_z + rz * (max_z - min_z)
        wy = valid_surface_height(terrain, rule, wx, wz)
        next unless wy
        next if rule.min_spacing > 0_f32 && too_close?(grid, wx, wz, cell, spacing_sq)

        insert_grid(grid, wx, wz, cell)
        normal = rule.align_to_normal? ? terrain.normal_at(wx, wz) : Garnet::Math::Vec3.new(0_f32, 1_f32, 0_f32)
        scale = rule.scale_min + rscale * (rule.scale_max - rule.scale_min)
        yaw = ryaw * 2_f32 * ::Math::PI.to_f32
        instances << FoliageInstance.new(Garnet::Math::Vec3.new(wx, wy, wz), yaw, normal, scale, rule.asset_id)
      end

      instances
    end

    private def self.scatter_extents(terrain : TerrainAsset, region : Garnet::Math::Bounds3D?) : Tuple(Float32, Float32, Float32, Float32)
      tbounds = terrain.bounds
      min_x = region ? {region.minimum.x, tbounds.minimum.x}.max : tbounds.minimum.x
      max_x = region ? {region.maximum.x, tbounds.maximum.x}.min : tbounds.maximum.x
      min_z = region ? {region.minimum.z, tbounds.minimum.z}.max : tbounds.minimum.z
      max_z = region ? {region.maximum.z, tbounds.maximum.z}.min : tbounds.maximum.z
      {min_x, max_x, min_z, max_z}
    end

    private def self.valid_surface_height(terrain : TerrainAsset, rule : FoliageRule,
                                          wx : Float32, wz : Float32) : Float32?
      return if terrain.hole_at?(wx, wz)
      wy = terrain.height_at(wx, wz)
      return if wy < rule.min_altitude || wy > rule.max_altitude
      slope = terrain.slope_at(wx, wz)
      return if slope < rule.min_slope || slope > rule.max_slope
      if layer = rule.splat_layer
        weights = terrain.splat_weights_at(wx, wz)
        return if layer < 0 || layer >= weights.size || weights[layer] < rule.min_splat_weight
      end
      wy
    end

    private def self.too_close?(grid : Hash(Tuple(Int32, Int32), Array(Tuple(Float32, Float32))),
                                wx : Float32, wz : Float32, cell : Float32, spacing_sq : Float32) : Bool
      gx = (wx / cell).floor.to_i
      gz = (wz / cell).floor.to_i
      {-1, 0, 1}.each do |off_z|
        {-1, 0, 1}.each do |off_x|
          bucket = grid[{gx + off_x, gz + off_z}]?
          next unless bucket
          bucket.each do |(px, pz)|
            dx = wx - px
            dz = wz - pz
            return true if dx * dx + dz * dz < spacing_sq
          end
        end
      end
      false
    end

    private def self.insert_grid(grid : Hash(Tuple(Int32, Int32), Array(Tuple(Float32, Float32))),
                                 wx : Float32, wz : Float32, cell : Float32) : Nil
      key = {(wx / cell).floor.to_i, (wz / cell).floor.to_i}
      (grid[key] ||= [] of Tuple(Float32, Float32)) << {wx, wz}
    end

    private def self.rand_f32(state : UInt64) : Tuple(UInt64, Float32)
      next_state = state &+ 0x9e3779b97f4a7c15_u64
      val = next_state
      val = (val ^ (val >> 30)) &* 0xbf58476d1ce4e5b9_u64
      val = (val ^ (val >> 27)) &* 0x94d049bb133111eb_u64
      val = val ^ (val >> 31)
      {next_state, ((val >> 40).to_f32 / (1_u64 << 24).to_f32)}
    end
  end
end
