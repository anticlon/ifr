/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): ifr-nx-1 <ifr-nx-1@ncut.edu.cn>
#include "rc24_volleyball/nodes.hpp"
#include <chrono>//查时间
#include <cmath>
#include <iostream>
#include <opencv2/opencv.hpp>

using namespace cv;
using namespace std;

/////////////////////////////////////////距离函数

// 定义距离函数
double dist(int x1, int y1, int x2, int y2) {
    return pow(x1 - x2, 2) + pow(y1 - y2, 2);
}

int main() {

    VideoCapture cap(0, CAP_DSHOW);// 打开摄像头
    if (!cap.isOpened()) {
        cout << "无法打开前置摄像头" << endl;
        return -1;
    }


    Point prevCircle;
    Point chosen;

    while (true) {

        Mat frame;
        cap.read(frame);
        //namedWindow("Frame", WINDOW_NORMAL);
        if (frame.empty()) {
            cout << "无法读取帧" << endl;
            break;
        }
        auto t1 = std::chrono::high_resolution_clock::now();// 获取当前时间


        resize(frame, frame, Size(), 0.5, 0.5);// 先降低像素
        Mat grayFrame, blueFrame;
        cvtColor(frame, grayFrame, COLOR_BGR2GRAY);// 转换颜色空间为HSV
        // 使用滤波器去噪
        Mat blurImage;
        //GaussianBlur(grayFrame, blurImage, Size(9, 9), 2, 2); // 高斯滤波
        //后者为输出
        //medianBlur(grayFrame, grayFrame, 7); // 中值滤波
        //blur(grayFrame, blurImage, Size(5, 5)); // 均值滤波

        //imshow("模糊滤波", blurImage);
        //waitKey(0);

        // 使用 Canny 边缘检测
        Mat edgesImage;
        //Canny(blurImage, edgesImage, 50, 200);
        Canny(grayFrame, edgesImage, 50, 200);
        //imshow("边缘检测", edgesImage);
        //waitKey(0);

        //clock_t t1 = clock();
        // 使用 HoughCircles 检测圆
        //#if 0
        auto t2 = std::chrono::high_resolution_clock::now();                                                         // 获取当前时间
        std::chrono::duration<double> time_span = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1);// 计算时间差

        std::cout << "以上代码1运行时长： " << time_span.count() << " 秒" << std::endl;
        //#endif
        vector<Vec3f> circles;
        //circles[0][2] = 0;
        // 设置Hough变换参数
        int minDist = 30;   // 最小距离
        int param1 = 200;   // Canny边缘检测高阈值  # 保持和和前面Canny的阈值一致
        int param2 = 15;    // Hough变换高阈值
        int minRadius = 20; // 最小半径
        int maxRadius = 100;// 最大半径
        HoughCircles(blurImage, circles, HOUGH_GRADIENT, 1, minDist, param1, param2, minRadius, maxRadius);
        //clock_t t2 = clock();
        // 在原图上绘制检测到的圆

#if 0
		for (size_t i = 0; i < circles.size(); i++)
		{
			Point center(cvRound(circles[i][0]), cvRound(circles[i][1]));
			int radius = cvRound(circles[i][2]);
			circle(frame, center, 3, Scalar(0, 255, 0), -1, 8, 0); // 绘制圆心
			circle(frame, center, radius, Scalar(0, 0, 255), 3, 8, 0); //绘制空心圆
		}
#endif
        //#if 0
        auto t3 = std::chrono::high_resolution_clock::now();                           // 获取当前时间
        time_span = std::chrono::duration_cast<std::chrono::duration<double>>(t3 - t2);// 计算时间差

        std::cout << "以上代码2运行时长： " << time_span.count() << " 秒" << std::endl;
        //#endif
        //////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //直接通过()操作符获取ROI区域dst(第一帧中的球图像)
        cv::Mat dst_first;

        double result_xiangsi = 9999;
        double r = 0;
        for (size_t i = 0; i < circles.size(); i++) {
            int centerX = cvRound(circles[i][0]);
            int centerY = cvRound(circles[i][1]);
            int radius = cvRound(circles[i][2]);
            if (chosen.x == 0 && chosen.y == 0) {
                chosen = Point(centerX, centerY);
                r = radius;
                //从圆的左上到圆的右下区域
                cv::Rect roi_first(centerX - radius, centerY - radius, 2 * radius, 2 * radius);
                roi_first &= cv::Rect(0, 0, blurImage.cols, blurImage.rows);
                dst_first = blurImage(roi_first);// 直接通过()操作符获取ROI区域dst(第一帧中的球图像)
                                                 //改
            }

            else if (prevCircle.x != 0 && prevCircle.y != 0) {
                //从圆的左上到圆的右下区域
                cv::Rect roi_later(centerX - centerY, centerX - radius, 2 * radius, 2 * radius);

                // 确保ROI在图像边界内
                roi_later &= cv::Rect(0, 0, blurImage.cols, blurImage.rows);
                cv::Mat dst_later = blurImage(roi_later);// 直接通过()操作符获取ROI区域dst(后面帧中的球图像)

                //以下为直方图比较参数
                int h_bins = 50;
                //int s_bins = 60;
                //int histSize[] = { h_bins, s_bins };
                int histSize[] = {h_bins};
                float h_ranges[] = {0, 180};// HSV色调范围为0-180
                //float s_ranges[] = { 0, 256 }; // HSV饱和度范围为0-256
                //const float* ranges[] = { h_ranges, s_ranges };
                const float *ranges[] = {h_ranges};
                int channels[] = {0};

                cv::Mat hist1, hist2;
                //calcHist(&dst_first, 1, channels, cv::noArray(), hist1, 2, histSize, ranges, true, false);
                //calcHist(&dst_later, 1, channels, cv::noArray(), hist2, 2, histSize, ranges, true, false);
                calcHist(&dst_first, 1, channels, cv::noArray(), hist1, 1, histSize, ranges, true, false);
                calcHist(&dst_later, 1, channels, cv::noArray(), hist2, 1, histSize, ranges, true, false);

                //较低的结果表示较高的相似性
                double temp_xiangsi = compareHist(hist1, hist2, cv::HISTCMP_CHISQR_ALT);

                //以下为距离判断
                if (temp_xiangsi < 28 && dist(chosen.x, chosen.y, prevCircle.x, prevCircle.y) > dist(centerX, centerY, prevCircle.x, prevCircle.y)) {
                    chosen = Point(centerX, centerY);
                    r = radius;
                }
            }
        }

        //chosen存储中心点xy坐标，circles[0][2]存储半径
        if (chosen.x != 0 && chosen.y != 0) {
            circle(frame, chosen, 1, Scalar(0, 100, 100), 3);                   // 绘制圆点
            circle(frame, chosen, cvRound(circles[0][2]), Scalar(255, 0, 0), 3);// 绘制圆
            prevCircle = chosen;
        }

        /////////////////////////////////////用于计算球与相机距离以及球位置
        int width = frame.cols;
        int height = frame.rows;
        double fx = 647, fy = 0.0, cx = 0.0, cy = 0.0;
        double ball = 21;//球的实际直径cm

        // 计算图像中心点的坐标
        int centerX = width / 2;
        int centerY = height / 2;
        //std::cout << "centerXXXXXXXXXXXX" << centerX;目前大小上是80和60
        //std::cout << "YYYYYYYYYYYYYY"<<centerY;
        double P = 2 * r;//直径长
        //double D = (ball * P) / fx; // 计算球体距离相机的实际距离
        double D = fx * ball / P;
        //距离D可以这样计算：D = f * (实际直径 / 照片中球的直径)。D是距离，f是焦距
        //#if 0
        auto t4 = std::chrono::high_resolution_clock::now();                           // 获取当前时间
        time_span = std::chrono::duration_cast<std::chrono::duration<double>>(t4 - t3);// 计算时间差

        std::cout << "以上代码3运行时长： " << time_span.count() << " 秒" << std::endl;
        //#endif
        cout << "x值为" << chosen.x << endl;
        cout << "y值为" << chosen.y << endl;
        cout << "球体距离相机的实际距离：" << D << endl;

        imshow("frame", frame);// 显示帧
        waitKey(1);
    }
    //destroyAllWindows();
    return 0;
}
