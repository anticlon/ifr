#ifndef IFR_ROS2_CV__PACKAGE_RM_BUFF_TRACKER__CUDAS__H
#define IFR_ROS2_CV__PACKAGE_RM_BUFF_TRACKER__CUDAS__H
#include <opencv2/core/cuda.hpp>
#include <opencv2/cudaimgproc.hpp>
#include <opencv2/opencv.hpp>
#include <cuda_runtime.h>

namespace buff_tracker::cudas {
    /**
    * @brief 快速的3x3腐蚀
    * @param src 原图像
    * @param dst 处理后图像
    * @param stream cuda流(可选)
    */
    void corrode(const cv::cuda::GpuMat &src,const cv::cuda::GpuMat &dst, 
                cv::cuda::Stream &stream = cv::cuda::Stream::Null());

    /**
    * @brief 快速的3x3膨胀
    * @param src 原图像
    * @param dst 处理后图像
    * @param stream cuda流(可选)
    */
    void dilate(const cv::cuda::GpuMat &src,const cv::cuda::GpuMat &dst, 
                cv::cuda::Stream &stream = cv::cuda::Stream::Null());

    /**
    * @brief 快速的5x5腐蚀
    * @param src 原图像
    * @param dst 处理后图像
    * @param stream cuda流(可选)
    */
    void dilate5x5(const cv::cuda::GpuMat &src,const cv::cuda::GpuMat &dst, 
                cv::cuda::Stream &stream = cv::cuda::Stream::Null());

    /**
    * @brief 从RGB三通道图像中获取Armor和Arrow两个阈值图,在使用前需要把图像三个通道拆分
    * @param r R通道图像
    * @param g G通道图像
    * @param b B通道图像
    * @param gpu_gray_arrow 储存arrow阈值图的变量
    * @param gpu_gray_armor 储存armor阈值图的变量
    * @param tr_arrow arrow阈值图的R阈值
    * @param tg_arrow arrow阈值图的G阈值
    * @param tb_arrow arrow阈值图的B阈值
    * @param tr_armor armor阈值图的R阈值
    * @param tg_armor armor阈值图的G阈值
    * @param tb_armor armor阈值图的B阈值
    * @param stream cuda流(可选)
    */
    void getColorFromRGB_optimized(const cv::cuda::GpuMat& r, const cv::cuda::GpuMat& g, const cv::cuda::GpuMat& b,
                    cv::cuda::GpuMat& gpu_gray_arrow, cv::cuda::GpuMat& gpu_gray_armor,
                    int thresh_arrow, int thresh_armor,
                    float tr_arrow, float tg_arrow, float tb_arrow,
                    float tr_armor, float tg_armor, float tb_armor,
                    cv::cuda::Stream& stream = cv::cuda::Stream::Null());

    /**
    * @brief 从Bayer图像中获取Armor和Arrow两个阈值图
    * @param src 原图像
    * @param dst_arrow 储存arrow阈值图的变量
    * @param dst_armor 储存armor阈值图的变量
    * @param th_arrow arrow阈值图的总阈值
    * @param th_arrow arrow阈值图的总阈值
    * @param tr_a arrow阈值图的R通道权重
    * @param tg_a arrow阈值图的G通道权重
    * @param tb_a arrow阈值图的B通道权重
    * @param tr_m armor阈值图的R通道权重
    * @param tg_m armor阈值图的G通道权重
    * @param tb_m armor阈值图的B通道权重
    * @param stream cuda流(可选)
    */
    void getColorFromBayerRG_optimized(const cv::cuda::GpuMat &src,
            cv::cuda::GpuMat& dst_arrow,
            cv::cuda::GpuMat& dst_armor,
            int  th_arrow,  int  th_armor,
            float tr_a, float tg_a, float tb_a,
            float tr_m, float tg_m, float tb_m,
            cv::cuda::Stream& stream_arrow = cv::cuda::Stream::Null());

    /**
     * @brief 从RGB三通道图像中通过HSV空间获取Armor和Arrow掩码（更鲁棒）
     * @param r     R通道图像
     * @param g     G通道图像
     * @param b     B通道图像
     * @param dst_arrow  输出 Arrow 掩码（0/255）
     * @param dst_armor  输出 Armor 掩码（0/255）
     * @param h_low_a    Arrow 的 H 最小值（0–360）
     * @param h_high_a   Arrow 的 H 最大值
     * @param s_low_a    Arrow 的 S 最小值（0–255）
     * @param s_high_a   Arrow 的 S 最大值
     * @param v_low_a    Arrow 的 V 最小值（0–255）
     * @param v_high_a   Arrow 的 V 最大值
     * @param h_low_m    Armor 的 H 最小值
     * @param h_high_m   Armor 的 H 最大值
     * @param s_low_m    Armor 的 S 最小值
     * @param s_high_m   Armor 的 S 最大值
     * @param v_low_m    Armor 的 V 最小值
     * @param v_high_m   Armor 的 V 最大值
     * @param stream     CUDA 流
     */
    void getColorFromRGB_hsv(
        const cv::cuda::GpuMat& r,   const cv::cuda::GpuMat& g,   const cv::cuda::GpuMat& b,
        cv::cuda::GpuMat& dst_arrow, cv::cuda::GpuMat& dst_armor,
        int h_low_a, int h_high_a, int s_low_a, int s_high_a, int v_low_a, int v_high_a,
        int h_low_m, int h_high_m, int s_low_m, int s_high_m, int v_low_m, int v_high_m,
        cv::cuda::Stream& stream = cv::cuda::Stream::Null());

    /**
     * @brief 从 Bayer‑RG 格式单通道图像中通过 HSV 空间获取 Armor/Arrow 掩码（更鲁棒）
     * @param src        原始 Bayer‑RG 单通道图
     * @param dst_arrow  输出 Arrow 掩码
     * @param dst_armor  输出 Armor 掩码
     * @param h_low_a    Arrow H 下界（0–360）
     * @param h_high_a   Arrow H 上界
     * @param s_low_a    Arrow S 下界（0–255）
     * @param s_high_a   Arrow S 上界
     * @param v_low_a    Arrow V 下界（0–255）
     * @param v_high_a   Arrow V 上界
     * @param h_low_m    Armor H 下界
     * @param h_high_m   Armor H 上界
     * @param s_low_m    Armor S 下界
     * @param s_high_m   Armor S 上界
     * @param v_low_m    Armor V 下界
     * @param v_high_m   Armor V 上界
     * @param stream     CUDA 流
     */
    void getColorFromBayerRG_hsv(
        const cv::cuda::GpuMat& src,
        cv::cuda::GpuMat& dst_arrow,
        cv::cuda::GpuMat& dst_armor,
        int h_low_a, int h_high_a, int s_low_a, int s_high_a, int v_low_a, int v_high_a,
        int h_low_m, int h_high_m, int s_low_m, int s_high_m, int v_low_m, int v_high_m,
        cv::cuda::Stream& stream = cv::cuda::Stream::Null());

}// namespace buff_tracker::cudas

#endif//IFR_ROS2_CV__PACKAGE_RM_BUFF_TRACKER__CUDAS__H