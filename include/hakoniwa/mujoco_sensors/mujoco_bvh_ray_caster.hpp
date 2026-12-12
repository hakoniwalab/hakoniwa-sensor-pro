#pragma once

#include <array>
#include <cstddef>
#include <functional>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include "hakoniwa/mujoco_sensors/mujoco_sensor_frame.hpp"
#include "hakoniwa/mujoco_sensors/ray_cast_thread_pool.hpp"
#include "hakoniwa/sensor_adapter/range_image_sensor_adapter.hpp"

namespace hakoniwa::mujoco_sensors {

namespace detail {
class PooledBvhRayCaster;
}

/**
 * @brief Searches the world with a static SAH BVH built at initialization. Traversal shares
 *        node visits across rays with a common origin and prunes each ray by its nearest hit.
 *        Moving bodies have per-cast bounds. Height fields use the distance found by the walk.
 *
 * Exact intersections, alpha filtering and ties follow mj_ray. The mount and excluded
 * body subtrees are skipped. Concurrent casts share the read-only model, data and BVH.
 */
class MujocoBvhRayCaster : public sensor_adapter::IRayCaster {
public:
    /// Mounted on a body: position [m] and orientation (w, x, y, z) in the body frame. The body
    /// and the bodies under it (the vehicle) are never hit. Returns false (with error) when the
    /// body does not exist or the model has a geom type this caster does not handle.
    bool initialize(const mjModel* model, const mjData* data, int body_id, const double position[3],
                    const double orientation[4], std::string& error);
    /// As above; the subtree of exclude_root_id is never hit either (-1: none).
    bool initialize(const mjModel* model, const mjData* data, int body_id, const double position[3],
                    const double orientation[4], int exclude_root_id, std::string& error);

    bool cast(const sensor_adapter::Ray* rays, std::size_t count, double max_distance,
              sensor_adapter::RayHit* hits, std::string& error) override;

    /// Share a batch among the pool's threads (nullptr: the calling thread only). The pool
    /// must outlive the caster's casts. The hits do not depend on the pool.
    void set_thread_pool(RayCastThreadPool* pool) { pool_ = pool; }

private:
    friend struct MujocoBvhRayCasterTestAccess;
    friend class detail::PooledBvhRayCaster;

    struct Best {
        mjtNum distance;
        int geom;
        mjtNum normal[3];
    };

    struct WorldNode {
        std::array<mjtNum, 6> bounds;
        int first;  // First geom in a leaf, or first of two adjacent children.
        int count;  // Zero for an internal node.
    };

    struct StackEntry {
        int node;
        mjtNum enter;
    };

    struct MeshPair {
        mjtNum bounds[6][2];
        int children[2];  // Pair of children, or -1 for a leaf.
        int triangle[2];  // Leaf index in MuJoCo traversal order.
    };

    struct MeshTriangle {
        float vertex[3][3];
        mjtNum plane[3];
    };

    struct HeightBlock {
        std::array<float, 2> heights;
        std::array<mjtNum, 2> extended_heights;
    };

    struct HeightField {
        std::vector<HeightBlock> blocks;
        std::array<float, 2> heights;
        mjtNum spacing[2];
    };

    struct HeightFieldGeom {
        int id;
        std::array<mjtNum, 6> bounds;
    };

    struct MovingBody {
        std::size_t first;
        std::size_t end;
    };

    struct DirectBounds {
        std::vector<std::array<mjtNum, 6>> bodies;
        std::vector<std::array<mjtNum, 6>> geoms;
    };

    struct Packet;
    struct PacketEntry;

    bool is_excluded(int geom_id) const;
    bool is_visible(int geom_id) const;
    void build_world();
    void build_meshes();
    void build_height_fields();
    DirectBounds refit_direct() const;
    mjtNum ray_hfield(int geom, const mjtNum start[3], const mjtNum dir[3], mjtNum limit, mjtNum normal[3]) const;
    mjtNum ray_mesh(int geom, const mjtNum start[3], const mjtNum dir[3], mjtNum limit, mjtNum normal[3]) const;
    mjtNum walk_mesh(int geom, int root, const mjtNum start[3], const mjtNum dir[3], const mjtNum local_start[3],
                     const mjtNum local_dir[3], const mjtNum inv[3], mjtNum limit, mjtNum normal[3]) const;
    void test_mesh_packet(int geom, unsigned active, const mjtNum start[3], const mjtNum dir[][3],
                          Best best[], mjtNum reach[]) const;
    static void use_hit(int geom, mjtNum distance, const mjtNum normal[3], Best& best);
    void test_geom(int geom, const mjtNum start[3], const mjtNum dir[3], Best& best) const;
    void test_direct(const DirectBounds& direct, const mjtNum start[3], const mjtNum dir[3],
                     const mjtNum inv[3], Best& best) const;
    void walk_world(const mjtNum start[3], const mjtNum dir[3], const mjtNum inv_dir[3],
                    StackEntry* stack, Best& best) const;
    void walk_packet(Packet& packet, unsigned mask, PacketEntry* stack) const;
    bool cast_batch(const sensor_adapter::Ray* rays, std::size_t count, double max_distance,
                    sensor_adapter::RayHit* hits, const std::function<void(std::size_t, std::size_t)>* process,
                    std::string& error);
    void cast_range(const sensor_adapter::Ray* rays, std::size_t begin, std::size_t end, mjtNum max_distance,
                    const mjtNum p[3], const mjtNum R[9], const DirectBounds& direct,
                    sensor_adapter::RayHit* hits) const;

    const mjModel* model_{nullptr};
    const mjData* data_{nullptr};
    MujocoSensorFrame frame_;
    int exclude_body_{-1};
    int exclude_root_{-1};
    std::vector<WorldNode> world_nodes_;
    std::vector<int> world_geoms_;
    std::vector<int> mesh_roots_;
    std::vector<MeshPair> mesh_pairs_;
    std::vector<MeshTriangle> mesh_triangles_;
    std::vector<HeightField> height_fields_;
    std::vector<HeightFieldGeom> height_field_geoms_;
    std::vector<MovingBody> moving_bodies_;
    std::vector<int> moving_geoms_;
    /// Planes stay outside the finite world and moving body bounds.
    std::vector<int> direct_geoms_;
    RayCastThreadPool* pool_{nullptr};
};

}  // namespace hakoniwa::mujoco_sensors
