//
// Created by yuanlu on 2023/1/2.
//

#ifndef IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__SORT__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__SORT__HPP

#include "Hungarian.hpp"
#include "KalmanTracker.hpp"
#include "targets.hpp"
#include <set>
#include <vector>

#ifndef IFR_ALGORITHM_SORT_DEBUG
#ifdef DEBUG
#define IFR_ALGORITHM_SORT_DEBUG (DEBUG && 0)
#else
#define IFR_ALGORITHM_SORT_DEBUG 0
#endif
#endif
namespace ifr_algorithm_sort {

    template<size_t dim>
    struct TrackingBox {
        int id{};
        BoundingBox<float, dim> box;

        TrackingBox() = default;

        TrackingBox(int id, BoundingBox<float, dim> box) : id(std::move(id)), box(std::move(box)) {}
    };

    template<size_t dim_>
    class SORT {
    public:
        static constexpr const auto dim = dim_;// 维度常量
        using BBox = BoundingBox<float, dim_>; // 定义边界框类型
        using TBox = TrackingBox<dim_>;        // 定义跟踪框类型

    public:
        const int min_hits;       // 最小命中次数
        const int max_age;        // 最大生命周期
        const double iouThreshold;// IOU阈值

        int frame_count = 0;                      // 帧计数
        std::vector<KalmanTracker<dim_>> trackers;// 卡尔曼跟踪器列表

        // 用于for循环的变量
        std::vector<BBox> predictedBoxes;          // 预测的边界框列表
        std::vector<double> iouMatrix;             // IOU矩阵
        std::vector<int> assignment;               // 分配结果
        std::set<signed int> unmatchedDetections;  // 未匹配的检测
        std::set<signed int> unmatchedTrajectories;// 未匹配的轨迹
        std::set<signed int> allItems;             // 所有项
        std::set<signed int> matchedItems;         // 匹配的项
        std::vector<cv::Point> matchedPairs;       // 匹配对
        std::vector<TBox> frameTrackingResult;     // 帧跟踪结果
        unsigned int trkNum = 0;                   // 跟踪器数量
        unsigned int detNum = 0;                   // 检测器数量

        int kf_count = 0;// 卡尔曼滤波器计数

        /**
         *
         * @param min_hits 最少命中次数, 大于此数量的才会被追踪
         * @param max_age 最大消失次数, 大于此值不出现的会被移除
         * @param iouThreshold iou阈值
         */
        explicit SORT(int min_hits = 3, int max_age = 1, double iouThreshold = 0.3)
            : min_hits(min_hits), max_age(max_age), iouThreshold(iouThreshold) {}

        std::vector<TBox> &handle(std::vector<BBox> tbs
#if IFR_ALGORITHM_SORT_DEBUG
                                  ,
                                  const cv::Mat &mat = cv::Mat()
#endif
        );

    private:
#if IFR_ALGORITHM_SORT_DEBUG

        static auto getRandomColor(std::size_t num) {
            cv::RNG rng(0xFFFFFFFF);
            std::vector<cv::Scalar_<int>> randColor(num);
            for (auto &color: randColor) rng.fill(color, cv::RNG::UNIFORM, 0, 256);
            return randColor;
        }

#endif
    };
}// namespace ifr_algorithm_sort


namespace ifr_algorithm_sort {

    template<size_t dim>
    std::vector<typename SORT<dim>::TBox> &SORT<dim>::handle(std::vector<BBox> bbs
#if IFR_ALGORITHM_SORT_DEBUG
                                                             ,
                                                             const cv::Mat &mat
#endif
    ) {
        frame_count++;

#if IFR_ALGORITHM_SORT_DEBUG
        auto start_time = cv::getTickCount();
#endif

        if (trackers.empty())// the first frame met
        {
            // initialize kalman trackers using first detections.
            for (auto &bb: bbs) {
                KalmanTracker trk = KalmanTracker(bb, kf_count);
                trackers.push_back(trk);
            }
            // output the first frame detections
            for (size_t id = 0; id < bbs.size(); ++id) {
                frameTrackingResult.emplace_back(static_cast<int>(id + 1), bbs[id]);
            }
            return frameTrackingResult;
        } else {

            ///////////////////////////////////////
            // 3.1. get predicted locations from existing trackers.
            predictedBoxes.clear();

            for (auto it = trackers.begin(); it != trackers.end();) {
                BBox pBox = (*it).predict();
                if (pBox.area() > 0) {
                    predictedBoxes.push_back(pBox);
                    it++;
                } else {
                    it = trackers.erase(it);
                    //cerr << "Box invalid at frame: " << frame_count << endl;
                }
            }

            ///////////////////////////////////////
            // 3.2. associate detections to tracked object (both represented as bounding boxes)
            // dets : detFrameData[fi]
            trkNum = predictedBoxes.size();
            detNum = bbs.size();

            iouMatrix.resize(trkNum * detNum, 0);

            for (unsigned int i = 0; i < trkNum; i++) {// compute iou matrix as a distance matrix
                for (unsigned int j = 0; j < detNum; j++) {
                    // use 1-iou because the hungarian algorithm computes a minimum-cost assignment.

                    iouMatrix[i * detNum + j] = 1 - predictedBoxes[i].calculateIOU(bbs[j]);
                }
            }

            // solve the assignment problem using hungarian algorithm.
            // the resulting assignment is [track(prediction) : detection], with len=preNum
            assignment.clear();
            HungarianAlgorithm::Solve(iouMatrix, trkNum, detNum, assignment);

            // find matches, unmatched_detections and unmatched_predictions
            unmatchedTrajectories.clear();
            unmatchedDetections.clear();
            allItems.clear();
            matchedItems.clear();

            if (detNum > trkNum) {//	there are unmatched detections

                for (unsigned int n = 0; n < detNum; n++)
                    allItems.insert(static_cast<int>(n));

                for (unsigned int i = 0; i < trkNum; ++i)
                    matchedItems.insert(assignment[i]);

                set_difference(allItems.begin(), allItems.end(),
                               matchedItems.begin(), matchedItems.end(),
                               std::insert_iterator<decltype(unmatchedDetections)>(unmatchedDetections,
                                                                                   unmatchedDetections.begin()));
            } else if (detNum < trkNum) {// there are unmatched trajectory/predictions

                for (unsigned int i = 0; i < trkNum; ++i)
                    if (assignment[i] == -1)// unassigned label will be set as -1 in the assignment algorithm
                        unmatchedTrajectories.insert(static_cast<int>(i));
            }// else;

            // filter out matched with low IOU
            matchedPairs.clear();
            for (unsigned int i = 0; i < trkNum; ++i) {
                if (assignment[i] == -1)// pass over invalid values
                    continue;
                if (1 - iouMatrix[i * detNum + assignment[i]] < iouThreshold) {
                    unmatchedTrajectories.insert(static_cast<int>(i));
                    unmatchedDetections.insert(assignment[i]);
                } else
                    matchedPairs.emplace_back(i, assignment[i]);
            }

            ///////////////////////////////////////
            // 3.3. updating trackers

            // update matched trackers with assigned detections.
            // each prediction is corresponding to a tracker
            int detIdx, trkIdx;
            for (auto &matchedPair: matchedPairs) {
                trkIdx = matchedPair.x;
                detIdx = matchedPair.y;
                trackers[trkIdx].update(bbs[detIdx]);
            }

            // create and initialise new trackers for unmatched detections
            for (auto umd: unmatchedDetections) {
                trackers.emplace_back(bbs[umd], kf_count);
            }

            // get trackers' output
            frameTrackingResult.clear();
            for (auto it = trackers.begin(); it != trackers.end();) {
                if (((*it).m_time_since_update < 1) &&
                    ((*it).m_hit_streak >= min_hits || frame_count <= min_hits)) {
                    TBox res;
                    res.box = (*it).get_state();
                    res.id = (*it).m_id + 1;
                    frameTrackingResult.push_back(res);
                    it++;
                } else
                    it++;

                // remove dead tracklet
                if (it != trackers.end() && (*it).m_time_since_update > max_age)
                    it = trackers.erase(it);
            }
        }


#if IFR_ALGORITHM_SORT_DEBUG
        if (mat.empty()) return frameTrackingResult;
        auto fps = 1 / (static_cast<double>(cv::getTickCount() - start_time) / cv::getTickFrequency());
        static auto randColor = getRandomColor(20);

        for (auto tb: frameTrackingResult) {
            cv::rectangle(mat, tb.box, randColor[tb.id % randColor.size()], 2, 8, 0);
            static const auto color_id = cv::Scalar(255, 0, 255);//帧率
            cv::putText(mat, std::to_string(tb.id), cv::Point2f(tb.box.x, tb.box.y + 15),
                        cv::FONT_HERSHEY_COMPLEX, 0.4, color_id);
        }

        static const auto color_fps = cv::Scalar(255, 0, 255);//帧率
        cv::putText(mat,
                    "fps: " + std::to_string((int) fps),
                    cv::Size(0, 30), cv::FONT_HERSHEY_COMPLEX, 0.8, color_fps);
        imshow("sort tracker debug", mat);
        cv::waitKey(10);
#endif
        return frameTrackingResult;
    }
}// namespace ifr_algorithm_sort


#endif// IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__SORT__HPP
