#ifndef IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__KALMANTRACKER__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__KALMANTRACKER__HPP

#include "targets.hpp"
#include <opencv2/core/mat.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/video/tracking.hpp>


namespace ifr_algorithm_sort {
    // This class represents the internel state of individual tracked objects observed as bounding box.
    //此类表示作为边界框观察到的单个跟踪对象的内部状态。
    template<size_t N>
    class KalmanTracker {
    public:
        using BBox = BoundingBox<float, N>;
        using CBox = CenterBox<float, N>;

        explicit KalmanTracker(int &kf_count) {
            init_kf(BBox());
            m_id = kf_count;
            //kf_count++;
        }

        KalmanTracker(BBox initRect, int &kf_count) {
            init_kf(initRect);
            m_id = kf_count;
            kf_count++;
        }

        ~KalmanTracker() { m_history.clear(); }

        BBox predict();

        void update(BBox stateMat);

        BBox get_state() const;


        int m_time_since_update = 0;
        int m_hits = 0;
        int m_hit_streak = 0;
        int m_age = 0;
        int m_id;

    private:
        void init_kf(const BBox &stateMat);

        cv::KalmanFilter kf;
        cv::Mat measurement;

        std::vector<BBox> m_history;
    };
}// namespace ifr_algorithm_sort


namespace ifr_algorithm_sort {
    // 初始化卡尔曼滤波器
    template<size_t N>
    void KalmanTracker<N>::init_kf(const BBox &stateMat) {
        int measureNum = N + 1 + (N - 1); // cx, cy, ..., s, r, ...
        int stateNum = measureNum + N + 1;// cx, cy, ..., s, r, ..., vx, vy, ..., vs
        kf = cv::KalmanFilter(stateNum, measureNum, 0);

        measurement = cv::Mat::zeros(measureNum, 1, CV_32F);

        cv::Mat_<float> transitionMatrix(stateNum, stateNum);
        cv::setIdentity(transitionMatrix);
        for (int i = 0; measureNum + i < stateNum; ++i) {
            transitionMatrix.at<float>(i, measureNum + i) = 1;//
        }
        kf.transitionMatrix = transitionMatrix;

        cv::setIdentity(kf.measurementMatrix);
        cv::setIdentity(kf.processNoiseCov, cv::Scalar::all(1e-2));
        cv::setIdentity(kf.measurementNoiseCov, cv::Scalar::all(1e-1));
        cv::setIdentity(kf.errorCovPost, cv::Scalar::all(1));

        // initialize state vector with bounding box in [cx,cy,s,r] style
        CBox(stateMat).toMat(kf.statePost);
    }


    // 预测估计的边界框
    template<size_t N>
    typename KalmanTracker<N>::BBox KalmanTracker<N>::predict() {
        // predict
        cv::Mat p = kf.predict();
        m_age += 1;

        if (m_time_since_update > 0)
            m_hit_streak = 0;
        m_time_since_update += 1;

        m_history.emplace_back(CBox(p));
        return m_history.back();
    }


    // 用观察到的边界框更新状态向量
    template<size_t N>
    void KalmanTracker<N>::update(KalmanTracker<N>::BBox stateMat) {
        m_time_since_update = 0;
        m_history.clear();
        m_hits += 1;
        m_hit_streak += 1;

        // measurement
        CBox(stateMat).toMat(measurement);

        // update
        kf.correct(measurement);
    }


    // 返回当前状态向量
    template<size_t N>
    typename KalmanTracker<N>::BBox KalmanTracker<N>::get_state() const {
        return CBox(kf.statePost);
    }

}// namespace ifr_algorithm_sort


#endif// IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__KALMANTRACKER__HPP
