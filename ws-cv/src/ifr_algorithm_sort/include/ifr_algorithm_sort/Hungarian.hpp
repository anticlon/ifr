///////////////////////////////////////////////////////////////////////////////
// Hungarian.h: Header file for Class HungarianAlgorithm.
//
// This is a C++ wrapper with slight modification of a hungarian algorithm implementation by Markus Buehren.
// The original implementation is a few mex-functions for use in MATLAB, found here:
// http://www.mathworks.com/matlabcentral/fileexchange/6543-functions-for-the-rectangular-assignment-problem
//
// Both this code and the orignal code are published under the BSD license.
// by Cong Ma, 2016
//

#ifndef IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__HUNGARIAN__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__HUNGARIAN__HPP

#include <iostream>
#include <vector>


namespace ifr_algorithm_sort {
    class HungarianAlgorithm {
    public:
        HungarianAlgorithm() = delete;

        static double Solve(const std::vector<double> &DistMatrix, const size_t &nRows, const size_t &nCols,
                            std::vector<int> &Assignment);

    private:
        static void
        assignmentoptimal(int *assignment, double *cost, double *distMatrix, size_t nOfRows, size_t nOfColumns);

        static void buildassignmentvector(int *assignment, const bool *starMatrix, size_t nOfRows, size_t nOfColumns);

        static void
        computeassignmentcost(const int *assignment, double *cost, const double *distMatrix, size_t nOfRows);

        static void
        step2a(int *assignment, double *distMatrix, bool *starMatrix, bool *newStarMatrix, bool *primeMatrix,
               bool *coveredColumns, bool *coveredRows, size_t nOfRows, size_t nOfColumns, size_t minDim);

        static void
        step2b(int *assignment, double *distMatrix, bool *starMatrix, bool *newStarMatrix, bool *primeMatrix,
               bool *coveredColumns, bool *coveredRows, size_t nOfRows, size_t nOfColumns, size_t minDim);

        static void step3(int *assignment, double *distMatrix, bool *starMatrix, bool *newStarMatrix, bool *primeMatrix,
                          bool *coveredColumns, bool *coveredRows, size_t nOfRows, size_t nOfColumns, size_t minDim);

        static void step4(int *assignment, double *distMatrix, bool *starMatrix, bool *newStarMatrix, bool *primeMatrix,
                          bool *coveredColumns, bool *coveredRows, size_t nOfRows, size_t nOfColumns, size_t minDim,
                          size_t row, size_t col);

        static void step5(int *assignment, double *distMatrix, bool *starMatrix, bool *newStarMatrix, bool *primeMatrix,
                          bool *coveredColumns, bool *coveredRows, size_t nOfRows, size_t nOfColumns, size_t minDim);
    };
}// namespace ifr_algorithm_sort

#endif// IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__HUNGARIAN__HPP
