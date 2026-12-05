require "json"
require "garnet-math"
require "garnet-graphics"

module Garnet::WorldGen
  # Captures exact pre-edit terrain values so any sculpt, smooth, flatten,
  # terrace, splat paint, hole edit, or erosion pass can be undone bit-for-bit.
  struct TerrainUndoDelta
    getter height_changes : Array(Tuple(Int32, Float32))
    getter splat_changes : Array(Tuple(Int32, Array(Float32)))
    getter hole_changes : Array(Tuple(Int32, Bool))

    def initialize(
      @height_changes = [] of Tuple(Int32, Float32),
      @splat_changes = [] of Tuple(Int32, Array(Float32)),
      @hole_changes = [] of Tuple(Int32, Bool),
    )
    end

    def empty? : Bool
      @height_changes.empty? && @splat_changes.empty? && @hole_changes.empty?
    end

    # Restores the recorded pre-edit values onto *terrain* and returns a new
    # delta that can redo the undone operation.
    def apply_inverse(terrain : TerrainAsset) : TerrainUndoDelta
      redo_heights = [] of Tuple(Int32, Float32)
      @height_changes.each do |(idx, old_val)|
        redo_heights << {idx, terrain.heights[idx]}
        terrain.heights[idx] = old_val
      end

      redo_splats = [] of Tuple(Int32, Array(Float32))
      layers = terrain.layer_count
      @splat_changes.each do |(vidx, old_weights)|
        base = vidx * layers
        current = Array(Float32).new(layers) { |layer| terrain.splats[base + layer] }
        redo_splats << {vidx, current}
        layers.times { |layer| terrain.splats[base + layer] = old_weights[layer] }
      end

      redo_holes = [] of Tuple(Int32, Bool)
      @hole_changes.each do |(cidx, old_hole)|
        redo_holes << {cidx, terrain.holes[cidx]}
        terrain.holes[cidx] = old_hole
      end

      TerrainUndoDelta.new(redo_heights, redo_splats, redo_holes)
    end
  end

  # Selected quadtree LOD chunk descriptor on a `TerrainAsset`.
  record TerrainChunk,
    col0 : Int32,
    row0 : Int32,
    cols : Int32,
    rows : Int32,
    lod : Int32,
    bounds : Garnet::Math::Bounds3D

  # Heightfield terrain with normalized multi-layer splat weights, cell hole
  # mask, invertible brush tools, hydraulic erosion, and LOD chunk meshing
  # (`garnet-terrain-v1`).
  class TerrainAsset
    SCHEMA = "garnet-terrain-v1"

    private record Serialized,
      schema : String,
      width : Int32,
      depth : Int32,
      cell_size : Float32,
      origin : Tuple(Float32, Float32, Float32),
      layer_names : Array(String),
      heights : Array(Float32),
      splats : Array(Float32),
      holes : Array(Bool) do
      include JSON::Serializable
    end

    getter width : Int32
    getter depth : Int32
    getter cell_size : Float32
    getter origin : Garnet::Math::Vec3
    getter layer_names : Array(String)
    getter heights : Array(Float32)
    getter splats : Array(Float32)
    getter holes : Array(Bool)

    def initialize(
      @width : Int32,
      @depth : Int32,
      *,
      @cell_size : Float32 = 1_f32,
      @origin : Garnet::Math::Vec3 = Garnet::Math::Vec3.zero,
      @layer_names : Array(String) = ["grass", "rock", "sand", "snow"],
      heights : Array(Float32)? = nil,
      splats : Array(Float32)? = nil,
      holes : Array(Bool)? = nil,
    )
      raise ArgumentError.new("Terrain dimensions must be >= 2") unless @width >= 2 && @depth >= 2
      raise ArgumentError.new("Terrain cell_size must be positive") unless @cell_size.finite? && @cell_size > 0_f32
      raise ArgumentError.new("Terrain requires at least one splat layer") if @layer_names.empty?

      vcount = @width * @depth
      @heights = heights ? heights.dup : Array(Float32).new(vcount, 0_f32)
      raise ArgumentError.new("Height count mismatch") unless @heights.size == vcount

      lcount = @layer_names.size
      @splats = if splats
                  splats.dup
                else
                  arr = Array(Float32).new(vcount * lcount, 0_f32)
                  vcount.times { |idx| arr[idx * lcount] = 1_f32 }
                  arr
                end
      raise ArgumentError.new("Splat count mismatch") unless @splats.size == vcount * lcount

      ccount = (@width - 1) * (@depth - 1)
      @holes = holes ? holes.dup : Array(Bool).new(ccount, false)
      raise ArgumentError.new("Hole count mismatch") unless @holes.size == ccount
    end

    def layer_count : Int32
      @layer_names.size
    end

    def world_width : Float32
      (@width - 1) * @cell_size
    end

    def world_depth : Float32
      (@depth - 1) * @cell_size
    end

    def height_grid(col : Int32, row : Int32) : Float32
      c = col.clamp(0, @width - 1)
      r = row.clamp(0, @depth - 1)
      @heights[r * @width + c]
    end

    def set_height_grid(col : Int32, row : Int32, value : Float32) : Nil
      return if col < 0 || col >= @width || row < 0 || row >= @depth
      @heights[row * @width + col] = value
    end

    # Bilinearly interpolated height at world coordinates `(x, z)`.
    def height_at(x : Float32, z : Float32) : Float32
      gx = ((x - @origin.x) / @cell_size).clamp(0_f32, (@width - 1).to_f32)
      gz = ((z - @origin.z) / @cell_size).clamp(0_f32, (@depth - 1).to_f32)
      x0 = gx.floor.to_i.clamp(0, @width - 2)
      z0 = gz.floor.to_i.clamp(0, @depth - 2)
      tx = gx - x0
      tz = gz - z0
      h00 = @heights[z0 * @width + x0]
      h10 = @heights[z0 * @width + x0 + 1]
      h01 = @heights[(z0 + 1) * @width + x0]
      h11 = @heights[(z0 + 1) * @width + x0 + 1]
      top = h00 + (h10 - h00) * tx
      bot = h01 + (h11 - h01) * tx
      @origin.y + top + (bot - top) * tz
    end

    # Smooth surface unit normal at world coordinates `(x, z)`.
    def normal_at(x : Float32, z : Float32) : Garnet::Math::Vec3
      eps = @cell_size * 0.5_f32
      hl = height_at(x - eps, z)
      hr = height_at(x + eps, z)
      hd = height_at(x, z - eps)
      hu = height_at(x, z + eps)
      Garnet::Math::Vec3.new(hl - hr, 2_f32 * eps, hd - hu).normalized
    end

    # Surface slope angle in radians (`0` = flat horizontal, `PI/2` = vertical).
    def slope_at(x : Float32, z : Float32) : Float32
      ::Math.acos(normal_at(x, z).y.clamp(-1_f32, 1_f32)).to_f32
    end

    # Bilinearly sampled normalized splat weights at world `(x, z)`.
    def splat_weights_at(x : Float32, z : Float32) : Array(Float32)
      gx = ((x - @origin.x) / @cell_size).clamp(0_f32, (@width - 1).to_f32)
      gz = ((z - @origin.z) / @cell_size).clamp(0_f32, (@depth - 1).to_f32)
      x0 = gx.floor.to_i.clamp(0, @width - 2)
      z0 = gz.floor.to_i.clamp(0, @depth - 2)
      tx = gx - x0
      tz = gz - z0
      layers = layer_count
      result = Array(Float32).new(layers, 0_f32)
      sum = 0_f32
      layers.times do |layer|
        w00 = @splats[(z0 * @width + x0) * layers + layer]
        w10 = @splats[(z0 * @width + x0 + 1) * layers + layer]
        w01 = @splats[((z0 + 1) * @width + x0) * layers + layer]
        w11 = @splats[((z0 + 1) * @width + x0 + 1) * layers + layer]
        val = (w00 + (w10 - w00) * tx) * (1_f32 - tz) + (w01 + (w11 - w01) * tx) * tz
        result[layer] = val
        sum += val
      end
      if sum > 1e-6_f32
        layers.times { |layer| result[layer] /= sum }
      end
      result
    end

    def hole_at?(x : Float32, z : Float32) : Bool
      gx = ((x - @origin.x) / @cell_size).floor.to_i
      gz = ((z - @origin.z) / @cell_size).floor.to_i
      return false if gx < 0 || gx >= @width - 1 || gz < 0 || gz >= @depth - 1
      @holes[gz * (@width - 1) + gx]
    end

    def bounds : Garnet::Math::Bounds3D
      min_y = Float32::INFINITY
      max_y = -Float32::INFINITY
      @heights.each do |val|
        min_y = val if val < min_y
        max_y = val if val > max_y
      end
      Garnet::Math::Bounds3D.new(
        Garnet::Math::Vec3.new(@origin.x, @origin.y + min_y, @origin.z),
        Garnet::Math::Vec3.new(@origin.x + world_width, @origin.y + max_y, @origin.z + world_depth)
      )
    end

    # Raises or lowers vertices inside *radius* around `(cx, cz)`.
    def sculpt_brush(cx : Float32, cz : Float32, radius : Float32, delta : Float32,
                     *, falloff : Float32 = 2_f32) : TerrainUndoDelta
      changes = [] of Tuple(Int32, Float32)
      each_vertex_in_brush(cx, cz, radius) do |idx, norm_dist|
        weight = (1_f32 - norm_dist) ** falloff
        changes << {idx, @heights[idx]}
        @heights[idx] += delta * weight
      end
      TerrainUndoDelta.new(height_changes: changes)
    end

    # Smooths vertices inside *radius* with a 3x3 neighborhood average.
    def smooth_brush(cx : Float32, cz : Float32, radius : Float32,
                     strength : Float32 = 0.5_f32, iterations : Int32 = 1) : TerrainUndoDelta
      originals = {} of Int32 => Float32
      iterations.times do
        snapshot = @heights.dup
        each_vertex_in_brush(cx, cz, radius) do |idx, norm_dist|
          col = idx % @width
          row = idx // @width
          avg = neighbor_average(snapshot, col, row)
          weight = (1_f32 - norm_dist) * strength.clamp(0_f32, 1_f32)
          originals[idx] = @heights[idx] unless originals.has_key?(idx)
          @heights[idx] = snapshot[idx] + (avg - snapshot[idx]) * weight
        end
      end
      changes = originals.map { |idx, val| {idx, val} }
      TerrainUndoDelta.new(height_changes: changes)
    end

    # Flattens vertices inside *radius* towards *target_height* (local height).
    def flatten_brush(cx : Float32, cz : Float32, radius : Float32, target_height : Float32,
                      strength : Float32 = 1_f32) : TerrainUndoDelta
      changes = [] of Tuple(Int32, Float32)
      each_vertex_in_brush(cx, cz, radius) do |idx, norm_dist|
        weight = (1_f32 - norm_dist) * strength.clamp(0_f32, 1_f32)
        changes << {idx, @heights[idx]}
        @heights[idx] = @heights[idx] + (target_height - @heights[idx]) * weight
      end
      TerrainUndoDelta.new(height_changes: changes)
    end

    # Quantizes heights inside *radius* into stepped terraces of height *step_height*.
    def terrace_brush(cx : Float32, cz : Float32, radius : Float32, step_height : Float32,
                      strength : Float32 = 0.8_f32) : TerrainUndoDelta
      raise ArgumentError.new("step_height must be positive") unless step_height > 0_f32
      changes = [] of Tuple(Int32, Float32)
      each_vertex_in_brush(cx, cz, radius) do |idx, norm_dist|
        weight = (1_f32 - norm_dist) * strength.clamp(0_f32, 1_f32)
        current = @heights[idx]
        snapped = (current / step_height).round * step_height
        changes << {idx, current}
        @heights[idx] = current + (snapped - current) * weight
      end
      TerrainUndoDelta.new(height_changes: changes)
    end

    # Paints *layer_index* splat weight inside *radius* and renormalizes all layers.
    def paint_splat_brush(cx : Float32, cz : Float32, radius : Float32, layer_index : Int32,
                          strength : Float32 = 0.5_f32) : TerrainUndoDelta
      layers = layer_count
      raise IndexError.new("Invalid splat layer #{layer_index}") if layer_index < 0 || layer_index >= layers
      changes = [] of Tuple(Int32, Array(Float32))
      each_vertex_in_brush(cx, cz, radius) do |idx, norm_dist|
        base = idx * layers
        old_weights = Array(Float32).new(layers) { |layer| @splats[base + layer] }
        changes << {idx, old_weights}
        alpha = (1_f32 - norm_dist) * strength.clamp(0_f32, 1_f32)
        sum = 0_f32
        layers.times do |layer|
          target = layer == layer_index ? 1_f32 : 0_f32
          updated = old_weights[layer] + (target - old_weights[layer]) * alpha
          @splats[base + layer] = updated
          sum += updated
        end
        if sum > 1e-6_f32
          layers.times { |layer| @splats[base + layer] /= sum }
        end
      end
      TerrainUndoDelta.new(splat_changes: changes)
    end

    # Marks or clears hole cells inside *radius* around `(cx, cz)`.
    def set_hole_brush(cx : Float32, cz : Float32, radius : Float32, hole : Bool) : TerrainUndoDelta
      changes = [] of Tuple(Int32, Bool)
      cols = @width - 1
      rows = @depth - 1
      rows.times do |row|
        wz = @origin.z + (row + 0.5_f32) * @cell_size
        cols.times do |col|
          wx = @origin.x + (col + 0.5_f32) * @cell_size
          dist = ::Math.sqrt((wx - cx) ** 2 + (wz - cz) ** 2).to_f32
          next if dist > radius
          cidx = row * cols + col
          next if @holes[cidx] == hole
          changes << {cidx, @holes[cidx]}
          @holes[cidx] = hole
        end
      end
      TerrainUndoDelta.new(hole_changes: changes)
    end

    # Deterministic particle-droplet hydraulic erosion pass. Carves slopes and
    # deposits sediment in flatter basins; returns an exact undo delta.
    def hydraulic_erosion(droplets : Int32, *, seed : UInt64 = 1_u64,
                          erosion_rate : Float32 = 0.3_f32,
                          deposition_rate : Float32 = 0.3_f32,
                          evaporation : Float32 = 0.02_f32,
                          max_steps : Int32 = 40) : TerrainUndoDelta
      originals = {} of Int32 => Float32
      state = seed == 0_u64 ? 0x9e3779b97f4a7c15_u64 : seed
      droplets.times do
        state, rx = next_rand(state)
        state, rz = next_rand(state)
        px = 1_f32 + rx * (@width - 3)
        pz = 1_f32 + rz * (@depth - 3)
        simulate_droplet(px, pz, originals, erosion_rate, deposition_rate, evaporation, max_steps)
      end
      changes = originals.map { |idx, val| {idx, val} }
      TerrainUndoDelta.new(height_changes: changes)
    end

    private def simulate_droplet(px : Float32, pz : Float32, originals : Hash(Int32, Float32),
                                 erosion_rate : Float32, deposition_rate : Float32,
                                 evaporation : Float32, max_steps : Int32) : Nil
      vx = 0_f32
      vz = 0_f32
      water = 1_f32
      sediment = 0_f32
      speed = 1_f32
      max_steps.times do
        gx = px.floor.to_i
        gz = pz.floor.to_i
        break unless inside_erosion_bounds?(gx, gz)
        grad_x, grad_z = grid_gradient(gx, gz)
        vx = vx * 0.5_f32 - grad_x * 0.5_f32
        vz = vz * 0.5_f32 - grad_z * 0.5_f32
        len = ::Math.sqrt(vx * vx + vz * vz).to_f32
        break if len < 1e-4_f32
        vx /= len
        vz /= len
        nx = px + vx
        nz = pz + vz
        break unless inside_erosion_bounds?(nx.floor.to_i, nz.floor.to_i)
        dh = sample_grid(nx, nz) - sample_grid(px, pz)
        sediment = erode_or_deposit(gz * @width + gx, dh, sediment, speed, water,
          erosion_rate, deposition_rate, originals)
        speed = ::Math.sqrt({speed * speed - dh * 4_f32, 0.1_f32}.max).to_f32
        water *= (1_f32 - evaporation)
        px = nx
        pz = nz
      end
    end

    private def inside_erosion_bounds?(gx : Int32, gz : Int32) : Bool
      gx >= 1 && gx < @width - 2 && gz >= 1 && gz < @depth - 2
    end

    private def erode_or_deposit(idx : Int32, dh : Float32, sediment : Float32,
                                 speed : Float32, water : Float32,
                                 erosion_rate : Float32, deposition_rate : Float32,
                                 originals : Hash(Int32, Float32)) : Float32
      capacity = ({-dh, 0.01_f32}.max) * speed * water * 4_f32
      originals[idx] = @heights[idx] unless originals.has_key?(idx)
      if sediment > capacity || dh > 0_f32
        amount = dh > 0_f32 ? {dh, sediment}.min : (sediment - capacity) * deposition_rate
        @heights[idx] += amount
        sediment - amount
      else
        amount = {(capacity - sediment) * erosion_rate, -dh}.min
        @heights[idx] -= amount
        sediment + amount
      end
    end

    # Partitions the terrain into chunks and chooses a distance-based LOD tier
    # (`0` = finest, `max_lod` = coarsest) for each chunk relative to *camera_pos*.
    def select_chunks(camera_pos : Garnet::Math::Vec3, *, chunk_size : Int32 = 16,
                      max_lod : Int32 = 3, lod_distance : Float32 = 32_f32) : Array(TerrainChunk)
      raise ArgumentError.new("chunk_size must be >= 2") unless chunk_size >= 2
      chunks = [] of TerrainChunk
      row = 0
      while row < @depth - 1
        rows = {chunk_size, @depth - 1 - row}.min
        col = 0
        while col < @width - 1
          cols = {chunk_size, @width - 1 - col}.min
          cb = chunk_bounds(col, row, cols, rows)
          dist = (cb.center - camera_pos).length
          lod = (dist / {lod_distance, 1_f32}.max).floor.to_i.clamp(0, max_lod)
          chunks << TerrainChunk.new(col, row, cols, rows, lod, cb)
          col += cols
        end
        row += rows
      end
      chunks
    end

    # Builds a `Graphics::Mesh3D` for *chunk*, stepping vertices by `1 << chunk.lod`
    # and omitting cells marked as holes.
    #
    # When *skirt_depth* is `nil`, chunks with `chunk.lod > 0` automatically emit
    # vertical perimeter skirts (depth `cell_size * (1 << chunk.lod) * 0.5`) to
    # hide T-junction cracks against neighboring higher-detail chunks. Pass
    # `skirt_depth: 0` to disable skirts, or a positive depth to force skirts on
    # any LOD tier.
    def build_chunk_mesh(chunk : TerrainChunk, *, skirt_depth : Number? = nil) : Garnet::Graphics::Mesh3D
      step = 1 << chunk.lod
      step = {step, chunk.cols, chunk.rows}.min
      step = 1 if step < 1

      depth = if explicit = skirt_depth
                val = explicit.to_f32
                raise ArgumentError.new("skirt_depth must be finite and nonnegative") unless val.finite? && val >= 0_f32
                val
              else
                chunk.lod > 0 ? @cell_size * step * 0.5_f32 : 0_f32
              end

      col_indices = build_axis_samples(chunk.col0, chunk.col0 + chunk.cols, step)
      row_indices = build_axis_samples(chunk.row0, chunk.row0 + chunk.rows, step)
      nx = col_indices.size
      nz = row_indices.size

      positions = Array(Float32).new(nx * nz * 3)
      normals = Array(Float32).new(nx * nz * 3)
      uvs = Array(Float32).new(nx * nz * 2)

      row_indices.each do |row|
        wz = @origin.z + row * @cell_size
        v = row.to_f32 / (@depth - 1)
        col_indices.each do |col|
          wx = @origin.x + col * @cell_size
          wy = @origin.y + @heights[row * @width + col]
          n = normal_at(wx, wz)
          u = col.to_f32 / (@width - 1)
          positions << wx << wy << wz
          normals << n.x << n.y << n.z
          uvs << u << v
        end
      end

      indices = [] of UInt32
      (nz - 1).times do |row_idx|
        (nx - 1).times do |col_idx|
          c_cell = col_indices[col_idx].clamp(0, @width - 2)
          r_cell = row_indices[row_idx].clamp(0, @depth - 2)
          next if @holes[r_cell * (@width - 1) + c_cell]
          i00 = (row_idx * nx + col_idx).to_u32
          i10 = (row_idx * nx + col_idx + 1).to_u32
          i01 = ((row_idx + 1) * nx + col_idx).to_u32
          i11 = ((row_idx + 1) * nx + col_idx + 1).to_u32
          indices << i00 << i01 << i10 << i10 << i01 << i11
        end
      end

      if depth > 0_f32 && nx >= 2 && nz >= 2
        append_chunk_skirts(positions, normals, uvs, indices, nx, nz, depth)
      end

      Garnet::Graphics::Mesh3D.new(
        Garnet::Graphics::Stream(Float32).new(positions),
        Garnet::Graphics::Stream(UInt32).new(indices),
        uvs: Garnet::Graphics::Stream(Float32).new(uvs),
        normals: Garnet::Graphics::Stream(Float32).new(normals)
      )
    end

    private def append_chunk_skirts(positions : Array(Float32), normals : Array(Float32),
                                    uvs : Array(Float32), indices : Array(UInt32),
                                    nx : Int32, nz : Int32, depth : Float32) : Nil
      # Top edge (row 0, col 0 -> nx-1): outward normal -Z
      append_skirt_strip(positions, normals, uvs, indices, depth, Array(Int32).new(nx) { |col| col })
      # Bottom edge (row nz-1, col nx-1 -> 0): outward normal +Z
      append_skirt_strip(positions, normals, uvs, indices, depth, Array(Int32).new(nx) { |idx| (nz - 1) * nx + (nx - 1 - idx) })
      # Left edge (col 0, row nz-1 -> 0): outward normal -X
      append_skirt_strip(positions, normals, uvs, indices, depth, Array(Int32).new(nz) { |idx| (nz - 1 - idx) * nx })
      # Right edge (col nx-1, row 0 -> nz-1): outward normal +X
      append_skirt_strip(positions, normals, uvs, indices, depth, Array(Int32).new(nz) { |row| row * nx + (nx - 1) })
    end

    private def append_skirt_strip(positions : Array(Float32), normals : Array(Float32),
                                   uvs : Array(Float32), indices : Array(UInt32),
                                   depth : Float32, edge_verts : Array(Int32)) : Nil
      base_skirt = (positions.size // 3).to_u32
      edge_verts.each do |v_idx|
        positions << positions[v_idx * 3] << (positions[v_idx * 3 + 1] - depth) << positions[v_idx * 3 + 2]
        normals << normals[v_idx * 3] << normals[v_idx * 3 + 1] << normals[v_idx * 3 + 2]
        uvs << uvs[v_idx * 2] << uvs[v_idx * 2 + 1]
      end
      (edge_verts.size - 1).times do |i|
        t0 = edge_verts[i].to_u32
        t1 = edge_verts[i + 1].to_u32
        b0 = base_skirt + i.to_u32
        b1 = base_skirt + (i + 1).to_u32
        indices << t0 << t1 << b0 << t1 << b1 << b0
      end
    end

    def to_json(json : JSON::Builder) : Nil
      Serialized.new(
        SCHEMA, @width, @depth, @cell_size,
        {@origin.x, @origin.y, @origin.z},
        @layer_names, @heights, @splats, @holes
      ).to_json(json)
    end

    def self.from_json(input : String | IO) : self
      data = Serialized.from_json(input)
      raise ArgumentError.new("Unsupported terrain schema #{data.schema.inspect}") unless data.schema == SCHEMA
      new(
        data.width, data.depth,
        cell_size: data.cell_size,
        origin: Garnet::Math::Vec3.new(data.origin[0], data.origin[1], data.origin[2]),
        layer_names: data.layer_names,
        heights: data.heights,
        splats: data.splats,
        holes: data.holes
      )
    end

    private def each_vertex_in_brush(cx : Float32, cz : Float32, radius : Float32, & : Int32, Float32 ->) : Nil
      return if radius <= 0_f32
      min_c = (((cx - radius - @origin.x) / @cell_size).floor.to_i).clamp(0, @width - 1)
      max_c = (((cx + radius - @origin.x) / @cell_size).ceil.to_i).clamp(0, @width - 1)
      min_r = (((cz - radius - @origin.z) / @cell_size).floor.to_i).clamp(0, @depth - 1)
      max_r = (((cz + radius - @origin.z) / @cell_size).ceil.to_i).clamp(0, @depth - 1)
      (min_r..max_r).each do |row|
        wz = @origin.z + row * @cell_size
        (min_c..max_c).each do |col|
          wx = @origin.x + col * @cell_size
          dist = ::Math.sqrt((wx - cx) ** 2 + (wz - cz) ** 2).to_f32
          next if dist > radius
          yield row * @width + col, dist / radius
        end
      end
    end

    private def neighbor_average(heights : Array(Float32), col : Int32, row : Int32) : Float32
      sum = 0_f32
      count = 0
      {-1, 0, 1}.each do |off_r|
        nr = row + off_r
        next if nr < 0 || nr >= @depth
        {-1, 0, 1}.each do |off_c|
          nc = col + off_c
          next if nc < 0 || nc >= @width
          sum += heights[nr * @width + nc]
          count += 1
        end
      end
      sum / count
    end

    private def grid_gradient(gx : Int32, gz : Int32) : Tuple(Float32, Float32)
      hl = @heights[gz * @width + gx - 1]
      hr = @heights[gz * @width + gx + 1]
      hd = @heights[(gz - 1) * @width + gx]
      hu = @heights[(gz + 1) * @width + gx]
      {(hr - hl) * 0.5_f32, (hu - hd) * 0.5_f32}
    end

    private def sample_grid(gx : Float32, gz : Float32) : Float32
      x0 = gx.floor.to_i.clamp(0, @width - 2)
      z0 = gz.floor.to_i.clamp(0, @depth - 2)
      tx = gx - x0
      tz = gz - z0
      h00 = @heights[z0 * @width + x0]
      h10 = @heights[z0 * @width + x0 + 1]
      h01 = @heights[(z0 + 1) * @width + x0]
      h11 = @heights[(z0 + 1) * @width + x0 + 1]
      top = h00 + (h10 - h00) * tx
      bot = h01 + (h11 - h01) * tx
      top + (bot - top) * tz
    end

    private def chunk_bounds(col0 : Int32, row0 : Int32, cols : Int32, rows : Int32) : Garnet::Math::Bounds3D
      min_y = Float32::INFINITY
      max_y = -Float32::INFINITY
      (row0..(row0 + rows)).each do |row|
        (col0..(col0 + cols)).each do |col|
          val = @heights[row * @width + col]
          min_y = val if val < min_y
          max_y = val if val > max_y
        end
      end
      Garnet::Math::Bounds3D.new(
        Garnet::Math::Vec3.new(@origin.x + col0 * @cell_size, @origin.y + min_y, @origin.z + row0 * @cell_size),
        Garnet::Math::Vec3.new(@origin.x + (col0 + cols) * @cell_size, @origin.y + max_y, @origin.z + (row0 + rows) * @cell_size)
      )
    end

    private def build_axis_samples(start_idx : Int32, end_idx : Int32, step : Int32) : Array(Int32)
      samples = [] of Int32
      cur = start_idx
      while cur < end_idx
        samples << cur
        cur += step
      end
      samples << end_idx
      samples
    end

    private def next_rand(state : UInt64) : Tuple(UInt64, Float32)
      next_state = state &+ 0x9e3779b97f4a7c15_u64
      val = next_state
      val = (val ^ (val >> 30)) &* 0xbf58476d1ce4e5b9_u64
      val = (val ^ (val >> 27)) &* 0x94d049bb133111eb_u64
      val = val ^ (val >> 31)
      {next_state, ((val >> 40).to_f32 / (1_u64 << 24).to_f32)}
    end
  end
end
