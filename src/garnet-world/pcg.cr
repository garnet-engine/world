require "json"
require "garnet-ecs"
require "./terrain"

module Garnet::WorldGen
  # Deterministic seeded Procedural Content Generation (PCG) node graph
  # (`garnet-pcg-v1`) for scattering meshes and props over terrains, grids,
  # and splines.
  module Pcg
    SCHEMA = "garnet-pcg-v1"

    # A single procedural point flowing between PCG nodes.
    struct Point
      getter position : Garnet::Math::Vec3
      getter rotation_y : Float32
      getter scale : Float32
      getter density : Float32
      getter asset_id : String
      getter attributes : Hash(String, Float32)

      def initialize(
        @position : Garnet::Math::Vec3,
        @rotation_y : Float32 = 0_f32,
        @scale : Float32 = 1_f32,
        @density : Float32 = 1_f32,
        @asset_id : String = "",
        @attributes : Hash(String, Float32) = {} of String => Float32,
      )
      end

      def with_transform(position : Garnet::Math::Vec3 = @position,
                         rotation_y : Float32 = @rotation_y,
                         scale : Float32 = @scale) : self
        self.class.new(position, rotation_y, scale, @density, @asset_id, @attributes.dup)
      end

      def with_density(density : Float32) : self
        self.class.new(@position, @rotation_y, @scale, density, @asset_id, @attributes.dup)
      end

      def with_asset(asset_id : String) : self
        self.class.new(@position, @rotation_y, @scale, @density, asset_id, @attributes.dup)
      end
    end

    # Supported PCG graph node operations.
    enum NodeKind
      SurfaceSampler
      GridSampler
      SplineSampler
      DensityNoise
      SlopeAltitudeFilter
      BoundsExclusion
      TransformJitter
      PoissonPrune
      AttributeFilter
      MeshSpawner
    end

    # Single node inside a `Pcg::Graph`.
    struct Node
      include JSON::Serializable

      getter id : String
      getter kind : NodeKind
      getter inputs : Array(String)
      getter params : Hash(String, Float64)
      getter string_params : Hash(String, String)
      getter control_points : Array(Tuple(Float32, Float32, Float32))

      def initialize(
        @id : String,
        @kind : NodeKind,
        *,
        @inputs : Array(String) = [] of String,
        @params : Hash(String, Float64) = {} of String => Float64,
        @string_params : Hash(String, String) = {} of String => String,
        @control_points : Array(Tuple(Float32, Float32, Float32)) = [] of Tuple(Float32, Float32, Float32),
      )
      end
    end

    # ECS component attached to entities spawned by `Pcg.spawn`.
    struct PlacedComponent < Garnet::Component
      getter asset_id : String
      getter position : Garnet::Math::Vec3
      getter rotation_y : Float32
      getter scale : Float32

      def initialize(@asset_id : String, @position : Garnet::Math::Vec3,
                     @rotation_y : Float32, @scale : Float32)
      end
    end

    # Deterministic PCG DAG (`garnet-pcg-v1`).
    class Graph
      private record Serialized,
        schema : String,
        seed : UInt64,
        output_node : String,
        nodes : Array(Node) do
        include JSON::Serializable
      end

      getter seed : UInt64
      property output_node : String
      getter nodes : Array(Node)

      def initialize(@seed : UInt64 = 1_u64, @output_node : String = "",
                     @nodes : Array(Node) = [] of Node)
      end

      def add_node(node : Node) : self
        @nodes << node
        @output_node = node.id if @output_node.empty?
        self
      end

      # Evaluates the graph deterministically and returns the final point set
      # produced by `#output_node` (or the last node if unset).
      def evaluate(*, terrain : TerrainAsset? = nil,
                   exclusions : Array(Garnet::Math::Bounds3D) = [] of Garnet::Math::Bounds3D,
                   seed_override : UInt64? = nil) : Array(Point)
        return [] of Point if @nodes.empty?
        target_id = @output_node.empty? ? @nodes.last.id : @output_node
        by_id = {} of String => Node
        @nodes.each { |node| by_id[node.id] = node }
        raise KeyError.new("Unknown PCG output node #{target_id.inspect}") unless by_id.has_key?(target_id)

        cache = {} of String => Array(Point)
        visiting = Set(String).new
        active_seed = seed_override || @seed
        eval_node(target_id, by_id, cache, visiting, terrain, exclusions, active_seed)
      end

      def to_json(json : JSON::Builder) : Nil
        Serialized.new(SCHEMA, @seed, @output_node, @nodes).to_json(json)
      end

      def self.from_json(input : String | IO) : self
        data = Serialized.from_json(input)
        raise ArgumentError.new("Unsupported PCG schema #{data.schema.inspect}") unless data.schema == SCHEMA
        new(data.seed, data.output_node, data.nodes)
      end

      private def eval_node(id : String, by_id : Hash(String, Node),
                            cache : Hash(String, Array(Point)),
                            visiting : Set(String),
                            terrain : TerrainAsset?,
                            exclusions : Array(Garnet::Math::Bounds3D),
                            base_seed : UInt64) : Array(Point)
        if cached = cache[id]?
          return cached
        end
        raise ArgumentError.new("Cycle detected in PCG graph at node #{id.inspect}") unless visiting.add?(id)
        node = by_id[id]? || raise KeyError.new("Unknown PCG input node #{id.inspect}")

        merged = [] of Point
        node.inputs.each do |input_id|
          merged.concat(eval_node(input_id, by_id, cache, visiting, terrain, exclusions, base_seed))
        end

        node_seed = mix_seed(base_seed, id)
        result = run_node(node, merged, terrain, exclusions, node_seed)
        visiting.delete(id)
        cache[id] = result
        result
      end

      private def run_node(node : Node, input : Array(Point), terrain : TerrainAsset?,
                           exclusions : Array(Garnet::Math::Bounds3D), seed : UInt64) : Array(Point)
        case node.kind
        in .surface_sampler?       then run_surface_sampler(node, terrain, seed)
        in .grid_sampler?          then run_grid_sampler(node, terrain)
        in .spline_sampler?        then run_spline_sampler(node, terrain)
        in .density_noise?         then run_density_noise(node, input, seed)
        in .slope_altitude_filter? then run_slope_altitude_filter(node, input, terrain)
        in .bounds_exclusion?      then run_bounds_exclusion(input, exclusions)
        in .transform_jitter?      then run_transform_jitter(node, input, seed)
        in .poisson_prune?         then run_poisson_prune(node, input)
        in .attribute_filter?      then run_attribute_filter(node, input)
        in .mesh_spawner?          then run_mesh_spawner(node, input)
        end
      end

      private def run_surface_sampler(node : Node, terrain : TerrainAsset?, seed : UInt64) : Array(Point)
        return [] of Point unless terrain
        count = node.params.fetch("count", 64.0).to_i
        bounds = terrain.bounds
        state = seed
        points = [] of Point
        count.times do
          state, rx = rand_f32(state)
          state, rz = rand_f32(state)
          wx = bounds.minimum.x + rx * (bounds.maximum.x - bounds.minimum.x)
          wz = bounds.minimum.z + rz * (bounds.maximum.z - bounds.minimum.z)
          next if terrain.hole_at?(wx, wz)
          wy = terrain.height_at(wx, wz)
          points << Point.new(Garnet::Math::Vec3.new(wx, wy, wz))
        end
        points
      end

      private def run_grid_sampler(node : Node, terrain : TerrainAsset?) : Array(Point)
        min_x = node.params.fetch("min_x", 0.0).to_f32
        max_x = node.params.fetch("max_x", 10.0).to_f32
        min_z = node.params.fetch("min_z", 0.0).to_f32
        max_z = node.params.fetch("max_z", 10.0).to_f32
        step = {node.params.fetch("step", 2.0).to_f32, 0.1_f32}.max
        points = [] of Point
        wz = min_z
        while wz <= max_z + 1e-4_f32
          wx = min_x
          while wx <= max_x + 1e-4_f32
            if terrain
              unless terrain.hole_at?(wx, wz)
                points << Point.new(Garnet::Math::Vec3.new(wx, terrain.height_at(wx, wz), wz))
              end
            else
              points << Point.new(Garnet::Math::Vec3.new(wx, 0_f32, wz))
            end
            wx += step
          end
          wz += step
        end
        points
      end

      private def run_spline_sampler(node : Node, terrain : TerrainAsset?) : Array(Point)
        pts = node.control_points
        return [] of Point if pts.size < 2
        spacing = {node.params.fetch("spacing", 1.0).to_f32, 0.1_f32}.max
        result = [] of Point
        (pts.size - 1).times do |seg|
          a = Garnet::Math::Vec3.new(pts[seg][0], pts[seg][1], pts[seg][2])
          b = Garnet::Math::Vec3.new(pts[seg + 1][0], pts[seg + 1][1], pts[seg + 1][2])
          delta = b - a
          len = delta.length
          steps = {(len / spacing).floor.to_i, 1}.max
          yaw = ::Math.atan2(delta.x, delta.z).to_f32
          steps.times do |idx|
            t = idx.to_f32 / steps
            pos = a + delta * t
            if terrain
              pos = Garnet::Math::Vec3.new(pos.x, terrain.height_at(pos.x, pos.z), pos.z)
            end
            result << Point.new(pos, rotation_y: yaw)
          end
        end
        result
      end

      private def run_density_noise(node : Node, input : Array(Point), seed : UInt64) : Array(Point)
        freq = node.params.fetch("frequency", 0.1).to_f32
        threshold = node.params.fetch("threshold", 0.35).to_f32
        result = [] of Point
        input.each do |point|
          val = value_noise_2d(point.position.x * freq, point.position.z * freq, seed)
          next if val < threshold
          result << point.with_density(point.density * val)
        end
        result
      end

      private def run_slope_altitude_filter(node : Node, input : Array(Point),
                                            terrain : TerrainAsset?) : Array(Point)
        min_alt = node.params.fetch("min_altitude", -1e9).to_f32
        max_alt = node.params.fetch("max_altitude", 1e9).to_f32
        min_slope = node.params.fetch("min_slope", 0.0).to_f32
        max_slope = node.params.fetch("max_slope", ::Math::PI / 2.0).to_f32
        input.select do |point|
          next false if point.position.y < min_alt || point.position.y > max_alt
          if terrain
            slope = terrain.slope_at(point.position.x, point.position.z)
            slope >= min_slope && slope <= max_slope
          else
            true
          end
        end
      end

      private def run_bounds_exclusion(input : Array(Point),
                                       exclusions : Array(Garnet::Math::Bounds3D)) : Array(Point)
        return input if exclusions.empty?
        input.reject do |point|
          pos = point.position
          exclusions.any? do |box|
            pos.x >= box.minimum.x && pos.x <= box.maximum.x &&
              pos.y >= box.minimum.y && pos.y <= box.maximum.y &&
              pos.z >= box.minimum.z && pos.z <= box.maximum.z
          end
        end
      end

      private def run_transform_jitter(node : Node, input : Array(Point), seed : UInt64) : Array(Point)
        pos_jitter = node.params.fetch("position_jitter", 0.0).to_f32
        yaw_jitter = node.params.fetch("yaw_jitter", ::Math::PI * 2.0).to_f32
        scale_min = node.params.fetch("scale_min", 0.85).to_f32
        scale_max = node.params.fetch("scale_max", 1.15).to_f32
        state = seed
        input.map do |point|
          state, rx = rand_f32(state)
          state, rz = rand_f32(state)
          state, ryaw = rand_f32(state)
          state, rscale = rand_f32(state)
          pos = Garnet::Math::Vec3.new(
            point.position.x + (rx * 2_f32 - 1_f32) * pos_jitter,
            point.position.y,
            point.position.z + (rz * 2_f32 - 1_f32) * pos_jitter
          )
          yaw = point.rotation_y + (ryaw - 0.5_f32) * yaw_jitter
          scale = point.scale * (scale_min + rscale * (scale_max - scale_min))
          point.with_transform(position: pos, rotation_y: yaw, scale: scale)
        end
      end

      private def run_poisson_prune(node : Node, input : Array(Point)) : Array(Point)
        min_dist = node.params.fetch("min_distance", 1.5).to_f32
        return input if min_dist <= 0_f32
        cell = min_dist
        min_sq = min_dist * min_dist
        grid = {} of Tuple(Int32, Int32) => Array(Garnet::Math::Vec3)
        kept = [] of Point
        input.each do |point|
          gx = (point.position.x / cell).floor.to_i
          gz = (point.position.z / cell).floor.to_i
          next if neighbor_within?(grid, point.position, gx, gz, min_sq)
          (grid[{gx, gz}] ||= [] of Garnet::Math::Vec3) << point.position
          kept << point
        end
        kept
      end

      private def neighbor_within?(grid : Hash(Tuple(Int32, Int32), Array(Garnet::Math::Vec3)),
                                   pos : Garnet::Math::Vec3, gx : Int32, gz : Int32, min_sq : Float32) : Bool
        {-1, 0, 1}.each do |off_z|
          {-1, 0, 1}.each do |off_x|
            bucket = grid[{gx + off_x, gz + off_z}]?
            next unless bucket
            bucket.each do |other|
              dx = pos.x - other.x
              dz = pos.z - other.z
              return true if dx * dx + dz * dz < min_sq
            end
          end
        end
        false
      end

      private def run_attribute_filter(node : Node, input : Array(Point)) : Array(Point)
        attr = node.string_params.fetch("attribute", "density")
        min_val = node.params.fetch("min", 0.0).to_f32
        max_val = node.params.fetch("max", Float64::INFINITY).to_f32
        input.select do |point|
          val = attr == "density" ? point.density : point.attributes.fetch(attr, 0_f32)
          val >= min_val && val <= max_val
        end
      end

      private def run_mesh_spawner(node : Node, input : Array(Point)) : Array(Point)
        asset = node.string_params.fetch("asset_id", "prop.default")
        input.map(&.with_asset(asset))
      end

      private def mix_seed(base : UInt64, id : String) : UInt64
        hash = base ^ 0xcbf29ce484222325_u64
        id.each_byte do |byte|
          hash ^= byte.to_u64
          hash &*= 0x100000001b3_u64
        end
        hash == 0_u64 ? 1_u64 : hash
      end

      private def rand_f32(state : UInt64) : Tuple(UInt64, Float32)
        next_state = state &+ 0x9e3779b97f4a7c15_u64
        val = next_state
        val = (val ^ (val >> 30)) &* 0xbf58476d1ce4e5b9_u64
        val = (val ^ (val >> 27)) &* 0x94d049bb133111eb_u64
        val = val ^ (val >> 31)
        {next_state, ((val >> 40).to_f32 / (1_u64 << 24).to_f32)}
      end

      private def value_noise_2d(x : Float32, z : Float32, seed : UInt64) : Float32
        x0 = x.floor.to_i
        z0 = z.floor.to_i
        fx = x - x0
        fz = z - z0
        ux = fx * fx * (3_f32 - 2_f32 * fx)
        uz = fz * fz * (3_f32 - 2_f32 * fz)
        n00 = lattice_hash(x0, z0, seed)
        n10 = lattice_hash(x0 + 1, z0, seed)
        n01 = lattice_hash(x0, z0 + 1, seed)
        n11 = lattice_hash(x0 + 1, z0 + 1, seed)
        top = n00 + (n10 - n00) * ux
        bot = n01 + (n11 - n01) * ux
        top + (bot - top) * uz
      end

      private def lattice_hash(gx : Int32, gz : Int32, seed : UInt64) : Float32
        h = seed ^ (gx.to_i64.to_u64! &* 0x9e3779b97f4a7c15_u64) ^ (gz.to_i64.to_u64! &* 0xbf58476d1ce4e5b9_u64)
        h = (h ^ (h >> 30)) &* 0xbf58476d1ce4e5b9_u64
        h = (h ^ (h >> 27)) &* 0x94d049bb133111eb_u64
        h = h ^ (h >> 31)
        ((h >> 40).to_f32 / (1_u64 << 24).to_f32)
      end
    end

    # Spawns an array of evaluated `Pcg::Point`s into a `Garnet::World` as
    # entities carrying `PlacedComponent`.
    def self.spawn(world : Garnet::World, points : Enumerable(Point)) : Array(Garnet::Entity)
      points.map do |point|
        world.spawn(PlacedComponent.new(point.asset_id, point.position, point.rotation_y, point.scale))
      end.to_a
    end
  end
end
