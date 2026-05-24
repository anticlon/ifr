/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#include "rc24_zed_volleyball/dbscan.hpp"
#include "nanoflann/nanoflann.hpp"

#include <algorithm>
#include <cstddef>

#include <cstdint>
#include <sensor_msgs/msg/detail/point_cloud2__struct.hpp>
#include <sensor_msgs/msg/detail/point_field__struct.hpp>
#include <stdexcept>
#include <type_traits>
#include <vector>
namespace rc24_zed_volleyball::dbscan {


    template<typename Point>
    struct adaptor {
        std::vector<Point> &points;
        adaptor(std::vector<Point> &points) : points(points) {}

        /// CRTP helper method
        //inline const Derived& derived() const { return obj; }

        // Must return the number of data points
        inline std::size_t kdtree_get_point_count() const { return points.size(); }

        // Returns the dim'th component of the idx'th point in the class:
        // Since this is inlined and the "dim" argument is typically an immediate value, the
        //  "if/else's" are actually solved at compile time.
        inline float kdtree_get_pt(const std::size_t idx, const std::size_t dim) const {
            return points[idx][dim];
        }

        // Optional bounding-box computation: return false to default to a standard bbox computation loop.
        //   Return true if the BBOX was already computed by the class and returned in "bb" so it can be avoided to redo it again.
        //   Look at bb.size() to find out the expected dimensionality (e.g. 2 or 3 for point clouds)
        template<class BBOX>
        bool kdtree_get_bbox(BBOX & /*bb*/) const { return false; }

        auto const *elem_ptr(const std::size_t idx) const {
            return &points[idx][0];
        }
    };


    auto sort_clusters(std::vector<std::vector<size_t>> &clusters) {
        for (auto &cluster: clusters) {
            std::sort(cluster.begin(), cluster.end());
        }
    }


    template<int n_cols, typename Adaptor>
    auto dbscan(const Adaptor &adapt, float eps, int min_pts) {
        eps *= eps;
        using namespace nanoflann;
        using my_kd_tree_t = KDTreeSingleIndexAdaptor<L2_Simple_Adaptor<float, decltype(adapt)>, decltype(adapt), n_cols>;

        auto index = my_kd_tree_t(n_cols, adapt, KDTreeSingleIndexAdaptorParams(10));
        index.buildIndex();

        const auto n_points = adapt.kdtree_get_point_count();
        auto visited = std::vector<bool>(n_points);
        auto clusters = std::vector<std::vector<size_t>>();
        auto matches = std::vector<std::pair<size_t, float>>();
        auto sub_matches = std::vector<std::pair<size_t, float>>();

        for (size_t i = 0; i < n_points; i++) {
            if (visited[i]) continue;

            index.radiusSearch(adapt.elem_ptr(i), eps, matches, SearchParams(32, 0.f, false));
            if (matches.size() < static_cast<size_t>(min_pts)) continue;
            visited[i] = true;

            auto cluster = std::vector({i});

            while (matches.empty() == false) {
                auto nb_idx = matches.back().first;
                matches.pop_back();
                if (visited[nb_idx]) continue;
                visited[nb_idx] = true;

                index.radiusSearch(adapt.elem_ptr(nb_idx), eps, sub_matches, SearchParams(32, 0.f, false));

                if (sub_matches.size() >= static_cast<size_t>(min_pts)) {
                    std::copy(sub_matches.begin(), sub_matches.end(), std::back_inserter(matches));
                }
                cluster.push_back(nb_idx);
            }
            clusters.emplace_back(std::move(cluster));
        }
        sort_clusters(clusters);
        return clusters;
    }


    auto dbscan(std::vector<point2> &data, float eps, int min_pts) -> std::vector<std::vector<size_t>> {
        const auto adapt = adaptor<point2>(data);

        return dbscan<2>(adapt, eps, min_pts);
    }


    auto dbscan(std::vector<point3> &data, float eps, int min_pts) -> std::vector<std::vector<size_t>> {
        const auto adapt = adaptor<point3>(data);

        return dbscan<3>(adapt, eps, min_pts);
    }
}// namespace rc24_zed_volleyball::dbscan