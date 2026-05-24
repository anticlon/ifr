#include "buff_tracker/cudas.h"
#include <opencv2/core/cuda_stream_accessor.hpp>
#include <cuda/std/limits>

namespace buff_tracker {
    namespace cudas {
        __global__ void corrode_call(cv::cuda::PtrStepSz<uint8_t> src,cv::cuda::PtrStepSz<uint8_t> dst){
            int _i = (int(threadIdx.x) + blockIdx.x * blockDim.x);
            int _j = (int(threadIdx.y) + blockIdx.y * blockDim.y);
            int i = _i + 1,j = _j + 1;
            if (i >= src.cols-1 || j >= src.rows-1) return;
            uint8_t a1 = src(j-1,i-1),  a2 = src(j-1,i),    a3 = src(j-1,i+1),
                    b1 = src(j,i-1),                        b3 = src(j,i+1),
                    c1 = src(j+1,i-1),  c2 = src(j+1,i),    c3 = src(j+1,i+1);
            dst(j, i) = (a1 && a2 && a3 && b1 && b3 && c1 && c2 && c3) ? 255 : 0;
        }

        __global__ void dilate_call(cv::cuda::PtrStepSz<uint8_t> src,cv::cuda::PtrStepSz<uint8_t> dst){
            int _i = (int(threadIdx.x) + blockIdx.x * blockDim.x);
            int _j = (int(threadIdx.y) + blockIdx.y * blockDim.y);
            int i = _i + 1,j = _j + 1;
            if (i >= src.cols-1 || j >= src.rows-1) return;
            uint8_t a1 = src(j-1,i-1),  a2 = src(j-1,i),    a3 = src(j-1,i+1),
                    b1 = src(j,i-1),                        b3 = src(j,i+1),
                    c1 = src(j+1,i-1),  c2 = src(j+1,i),    c3 = src(j+1,i+1);
            dst(j, i) = (a1 || a2 || a3 || b1 || b3 || c1 || c2 || c3) ? 255 : 0;
        }

        __global__ void dilate5x5_call(cv::cuda::PtrStepSz<uint8_t> src,cv::cuda::PtrStepSz<uint8_t> dst){
            int _i = (int(threadIdx.x) + blockIdx.x * blockDim.x);
            int _j = (int(threadIdx.y) + blockIdx.y * blockDim.y);
            int i = _i + 2,j = _j + 2;
            if (i >= src.cols - 2 || j >= src.rows - 2) return;
            uint8_t a1 = src(j-2,i-2),  a2 = src(j-2,i-1),  a3 = src(j-2,i+0),  a4 = src(j-2,i+1),  a5 = src(j-2,i+2),
                    b1 = src(j-1,i-2),  b2 = src(j-1,i-1),  b3 = src(j-1,i+0),  b4 = src(j-1,i+1),  b5 = src(j-1,i+2),
                    c1 = src(j+0,i-2),  c2 = src(j+0,i-1),                      c4 = src(j+0,i+1),  c5 = src(j+0,i+2),
                    d1 = src(j+1,i-2),  d2 = src(j+1,i-1),  d3 = src(j+1,i+0),  d4 = src(j+1,i+1),  d5 = src(j+1,i+2),
                    e1 = src(j+2,i-2),  e2 = src(j+2,i-1),  e3 = src(j+2,i+0),  e4 = src(j+2,i+1),  e5 = src(j+2,i+2);
            dst(j, i) = (a1 || a2 || a3 || a4 || a5 ||
                         b1 || b2 || b3 || b4 || b5 ||
                         c1 || c2 ||       c4 || c5 ||
                         d1 || d2 || d3 || d4 || d5 ||
                         e1 || e2 || e3 || e4 || e5) ? 255 : 0;
        }

        void corrode(const cv::cuda::GpuMat &src,const cv::cuda::GpuMat &dst,cv::cuda::Stream &stream){
            CV_DbgAssert(src.type() == CV_8UC1);

            dim3 blockDim(32, 32);
            dim3 gridDim((dst.cols + blockDim.x - 1) / blockDim.x, (dst.rows + blockDim.y - 1) / blockDim.y);

            auto s = cv::cuda::StreamAccessor::getStream(stream);
            corrode_call<<<gridDim, blockDim, 0, s>>>(src,dst);
        }

        void dilate(const cv::cuda::GpuMat &src,const cv::cuda::GpuMat &dst,cv::cuda::Stream &stream){
            CV_DbgAssert(src.type() == CV_8UC1);

            dim3 blockDim(32, 32);
            dim3 gridDim((dst.cols + blockDim.x - 1) / blockDim.x, (dst.rows + blockDim.y - 1) / blockDim.y);

            auto s = cv::cuda::StreamAccessor::getStream(stream);
            dilate_call<<<gridDim, blockDim, 0, s>>>(src,dst);
        }

        void dilate5x5(const cv::cuda::GpuMat &src,const cv::cuda::GpuMat &dst,cv::cuda::Stream &stream){
            CV_DbgAssert(src.type() == CV_8UC1);

            dim3 blockDim(32, 32);
            dim3 gridDim((dst.cols + blockDim.x - 1) / blockDim.x, (dst.rows + blockDim.y - 1) / blockDim.y);

            auto s = cv::cuda::StreamAccessor::getStream(stream);
            dilate5x5_call<<<gridDim, blockDim, 0, s>>>(src,dst);
        }

        // ============  核  函  数  ============
        __global__ void rgb2mask_dual_kernel(const cv::cuda::PtrStepSz<uint8_t> r,
                const cv::cuda::PtrStepSz<uint8_t> g,
                const cv::cuda::PtrStepSz<uint8_t> b,
                cv::cuda::PtrStepSz<uint8_t> dst_arrow,
                cv::cuda::PtrStepSz<uint8_t> dst_armor,
                int  th_arrow,  int  th_armor,
                float tr_a, float tg_a, float tb_a,
                float tr_m, float tg_m, float tb_m)
        {
            const int x = threadIdx.x + blockIdx.x * blockDim.x;
            const int y = threadIdx.y + blockIdx.y * blockDim.y;
            if (x >= r.cols || y >= r.rows) return;

            const uint8_t rv = r(y, x);
            const uint8_t gv = g(y, x);
            const uint8_t bv = b(y, x);

            const float v_arrow = tr_a * rv + tg_a * gv + tb_a * bv;
            const float v_armor = tr_m * rv + tg_m * gv + tb_m * bv;

            dst_arrow(y, x) = (v_arrow > th_arrow) ? 255 : 0;
            dst_armor(y, x) = (v_armor > th_armor) ? 255 : 0;
        }

        // ============  C++ 包装函数  ============
        void getColorFromRGB_optimized(const cv::cuda::GpuMat& r,
            const cv::cuda::GpuMat& g,
            const cv::cuda::GpuMat& b,
            cv::cuda::GpuMat& dst_arrow,
            cv::cuda::GpuMat& dst_armor,
            int  th_arrow,  int  th_armor,
            float tr_a, float tg_a, float tb_a,
            float tr_m, float tg_m, float tb_m,
            cv::cuda::Stream& stream)
        {
            // ----------- 参数检查 -----------
            CV_Assert(r.type() == CV_8UC1 && g.type() == CV_8UC1 && b.type() == CV_8UC1);
            CV_Assert(r.size() == g.size() && g.size() == b.size());
            CV_Assert(dst_arrow.type() == CV_8UC1);
            CV_Assert(dst_armor.type() == CV_8UC1);

            const dim3 block(32, 32);
            const dim3 grid((r.cols + block.x - 1) / block.x,
            (r.rows + block.y - 1) / block.y);
            auto s = cv::cuda::StreamAccessor::getStream(stream);
            rgb2mask_dual_kernel<<<grid, block, 0, s>>>(r, g, b,
                        dst_arrow, dst_armor,
                        th_arrow, th_armor,
                        tr_a, tg_a, tb_a,
                        tr_m, tg_m, tb_m);
        }

        // ============  核  函  数  ============
        __global__ void BayerRG2mask_dual_kernel(cv::cuda::PtrStepSz<uint8_t> src,
                cv::cuda::PtrStepSz<uint8_t> dst_arrow,
                cv::cuda::PtrStepSz<uint8_t> dst_armor,
                int  th_arrow,  int  th_armor,
                float tr_a, float tg_a, float tb_a,
                float tr_m, float tg_m, float tb_m)
        {
            const int x = threadIdx.x + blockIdx.x * blockDim.x;
            const int y = threadIdx.y + blockIdx.y * blockDim.y;
            const int i = x * 2;
            const int j = y * 2;
            if (x >= dst_arrow.cols || y >= dst_arrow.rows) return;

            const uint8_t rv = src(j, i);
            const uint8_t g1 = src(j, i + 1);
            const uint8_t g2 = src(j + 1, i);
            const uint8_t bv = src(j + 1, i + 1);
            const uint8_t gv = (g1 + g2) / 2;

            const float v_arrow = tr_a * rv + tg_a * gv + tb_a * bv;
            const float v_armor = tr_m * rv + tg_m * gv + tb_m * bv;

            dst_arrow(y, x) = (v_arrow > th_arrow) ? 255 : 0;
            dst_armor(y, x) = (v_armor > th_armor) ? 255 : 0;
        }

        // ============  C++ 包装函数  ============
        void getColorFromBayerRG_optimized(const cv::cuda::GpuMat &src,
            cv::cuda::GpuMat& dst_arrow,
            cv::cuda::GpuMat& dst_armor,
            int  th_arrow,  int  th_armor,
            float tr_a, float tg_a, float tb_a,
            float tr_m, float tg_m, float tb_m,
            cv::cuda::Stream& stream)
        {
            // ----------- 参数检查 -----------
            CV_Assert(dst_arrow.type() == CV_8UC1);
            CV_Assert(dst_armor.type() == CV_8UC1);
            CV_Assert(dst_armor.size() == dst_arrow.size());

            const dim3 block(32, 32);
            const dim3 grid((dst_arrow.cols + block.x - 1) / block.x,
            (dst_arrow.rows + block.y - 1) / block.y);
            auto s = cv::cuda::StreamAccessor::getStream(stream);
            BayerRG2mask_dual_kernel<<<grid, block, 0, s>>>(src,
                        dst_arrow, dst_armor,
                        th_arrow, th_armor,
                        tr_a, tg_a, tb_a,
                        tr_m, tg_m, tb_m);
        }

        /**
        * @brief 基于 HSV 空间的双通道掩码核函数
        */
        __global__ void rgb2mask_dual_hsv_kernel(
            const cv::cuda::PtrStepSz<uint8_t> r, 
            const cv::cuda::PtrStepSz<uint8_t> g,
            const cv::cuda::PtrStepSz<uint8_t> b,
            cv::cuda::PtrStepSz<uint8_t> dst_arrow,
            cv::cuda::PtrStepSz<uint8_t> dst_armor,
            // Arrow HSV 范围
            int h_low_a, int h_high_a, int s_low_a, int s_high_a, int v_low_a, int v_high_a,
            // Armor HSV 范围
            int h_low_m, int h_high_m, int s_low_m, int s_high_m, int v_low_m, int v_high_m)
        {
            int x = threadIdx.x + blockIdx.x * blockDim.x;
            int y = threadIdx.y + blockIdx.y * blockDim.y;
            if (x >= r.cols || y >= r.rows) return;

            // 1) 读取 RGB
            uint8_t rv = r(y, x), gv = g(y, x), bv = b(y, x);

            // 2) 计算 max/min/delta
            uint8_t maxv = max(max(rv, gv), bv);
            uint8_t minv = min(min(rv, gv), bv);
            uint8_t dv   = maxv - minv;

            // 3) 计算 H（0–360）、S（0–255）、V（0–255）
            int H;
            if (dv == 0) {
                H = 0;
            } else if (maxv == rv) {
                H = ((int)(gv - bv) * 60) / dv;
                if (H < 0) H += 360;
            } else if (maxv == gv) {
                H = ((int)(bv - rv) * 60) / dv + 120;
            } else {
                H = ((int)(rv - gv) * 60) / dv + 240;
            }
            uint8_t S = (maxv == 0 ? 0 : (dv * 255 / maxv));
            uint8_t V = maxv;

            // 4) 判断 HSV 是否在各自范围内
            bool ok_a = (h_low_a <= H && H <= h_high_a)
                    && (s_low_a <= S && S <= s_high_a)
                    && (v_low_a <= V && V <= v_high_a);
            bool ok_m = (h_low_m <= H && H <= h_high_m)
                    && (s_low_m <= S && S <= s_high_m)
                    && (v_low_m <= V && V <= v_high_m);

            dst_arrow(y, x) = ok_a ? 255 : 0;
            dst_armor(y, x) = ok_m ? 255 : 0;
        }

        /**
        * @brief Host 侧封装：通过 HSV 空间提取 Arrow / Armor 掩码
        */
        void getColorFromRGB_hsv(
            const cv::cuda::GpuMat& r,   const cv::cuda::GpuMat& g,   const cv::cuda::GpuMat& b,
            cv::cuda::GpuMat& dst_arrow, cv::cuda::GpuMat& dst_armor,
            int h_low_a, int h_high_a, int s_low_a, int s_high_a, int v_low_a, int v_high_a,
            int h_low_m, int h_high_m, int s_low_m, int s_high_m, int v_low_m, int v_high_m,
            cv::cuda::Stream& stream)
        {
            CV_Assert(r.type()==CV_8UC1 && g.type()==CV_8UC1 && b.type()==CV_8UC1);
            CV_Assert(r.size()==g.size() && g.size()==b.size());
            CV_Assert(dst_arrow.type()==CV_8UC1 && dst_armor.type()==CV_8UC1);
            CV_Assert(dst_arrow.size()==dst_armor.size());

            dim3 block(32, 32);
            dim3 grid((r.cols + block.x - 1) / block.x,
                    (r.rows + block.y - 1) / block.y);
            auto cuStream = cv::cuda::StreamAccessor::getStream(stream);
            rgb2mask_dual_hsv_kernel<<<grid, block, 0, cuStream>>>(
                r, g, b, dst_arrow, dst_armor,
                h_low_a, h_high_a, s_low_a, s_high_a, v_low_a, v_high_a,
                h_low_m, h_high_m, s_low_m, s_high_m, v_low_m, v_high_m
            );
        }

        /** 
        * @brief Bayer‑RG 单通道版 HSV 分割核
        */
        __global__ void bayer2mask_dual_hsv_kernel(
            const cv::cuda::PtrStepSz<uint8_t> src,
            cv::cuda::PtrStepSz<uint8_t> dst_arrow,
            cv::cuda::PtrStepSz<uint8_t> dst_armor,
            int h_low_a, int h_high_a, int s_low_a, int s_high_a, int v_low_a, int v_high_a,
            int h_low_m, int h_high_m, int s_low_m, int s_high_m, int v_low_m, int v_high_m)
        {
            int x = threadIdx.x + blockIdx.x * blockDim.x;
            int y = threadIdx.y + blockIdx.y * blockDim.y;
            if (x >= dst_arrow.cols || y >= dst_arrow.rows) return;

            // 1）从 2×2 Bayer‑RG 块里取出 R/G/B
            int i = x*2, j = y*2;
            uint8_t r = src(j+1, i+1);
            uint8_t g = (uint8_t)((src(j, i+1) + src(j+1, i)) / 2);
            uint8_t b = src(j, i);

            // 2）HSV 计算（同 RGB 版）
            uint8_t maxv = max(max(r,g), b);
            uint8_t minv = min(min(r,g), b);
            uint8_t dv   = maxv - minv;

            int H;
            if (dv == 0) {
                H = 0;
            } else if (maxv == r) {
                H = ((int)(g - b) * 60) / dv;
                if (H < 0) H += 360;
            } else if (maxv == g) {
                H = ((int)(b - r) * 60) / dv + 120;
            } else {
                H = ((int)(r - g) * 60) / dv + 240;
            }
            uint8_t S = (maxv==0 ? 0 : dv * 255 / maxv);
            uint8_t V = maxv;

            // 3）各自范围内就 255，否则 0
            bool ok_a = (h_low_a <= H && H <= h_high_a)
                    && (s_low_a <= S && S <= s_high_a)
                    && (v_low_a <= V && V <= v_high_a);

            bool ok_m = (h_low_m <= H && H <= h_high_m)
                    && (s_low_m <= S && S <= s_high_m)
                    && (v_low_m <= V && V <= v_high_m);

            dst_arrow(y, x) = ok_a ? 255 : 0;
            dst_armor(y, x) = ok_m ? 255 : 0;
        }

        /**
        * @brief Host 侧封装：Bayer‑RG 版 HSV 分割
        */
        void getColorFromBayerRG_hsv(
            const cv::cuda::GpuMat& src,
            cv::cuda::GpuMat& dst_arrow,
            cv::cuda::GpuMat& dst_armor,
            int h_low_a, int h_high_a, int s_low_a, int s_high_a, int v_low_a, int v_high_a,
            int h_low_m, int h_high_m, int s_low_m, int s_high_m, int v_low_m, int v_high_m,
            cv::cuda::Stream& stream)
        {
            CV_Assert(src.type() == CV_8UC1);
            CV_Assert(dst_arrow.type() == CV_8UC1 && dst_armor.type() == CV_8UC1);
            CV_Assert(dst_arrow.size() == dst_armor.size());

            dim3 block(32,32);
            dim3 grid((dst_arrow.cols + block.x-1)/block.x,
                    (dst_arrow.rows + block.y-1)/block.y);
            auto cuSt = cv::cuda::StreamAccessor::getStream(stream);
            bayer2mask_dual_hsv_kernel<<<grid,block,0,cuSt>>>(
                src, dst_arrow, dst_armor,
                h_low_a, h_high_a, s_low_a, s_high_a, v_low_a, v_high_a,
                h_low_m, h_high_m, s_low_m, s_high_m, v_low_m, v_high_m
            );
        }
    }
}