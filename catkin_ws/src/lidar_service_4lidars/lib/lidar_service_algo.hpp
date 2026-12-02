
#pragma once
#include <iostream>
#include <string>
#include <vector>
#include <memory>
#include <cstdint>
#include <array>

class HascoLidarAlgo
{
public:
    HascoLidarAlgo() = default;
    HascoLidarAlgo(const HascoLidarAlgo &) = delete;
    HascoLidarAlgo &operator=(const HascoLidarAlgo &) = delete;
    ~HascoLidarAlgo() = default;

    static HascoLidarAlgo &getInstance()
    {
        static HascoLidarAlgo instance;
        return instance;
    }

    static constexpr int NEIGHBORHOOD_SIZE = 3;
    static constexpr float VALID_THRESHOLD = 13.0f;
    static constexpr float LEFT_RIGHT_THRESHOLD = 0.5f;
    
    static constexpr std::array<float, 4> THRESHOLDS = {0.0f, 13.0f, 173.0f, 9999.0f};
    static constexpr std::array<float, 4> DIFF_THRESHOLDS = {0.0f, 0.3f, 9999.0f, 2.0f};
    static constexpr std::array<int, 4> COUNT_THRESHOLDS = {0, 4, 2, 2};

    void alogApi_Run_CalculateAverage(const float *pos_in, float *pos_out, uint16_t rows, uint16_t cols);
    void alogApi_Run_DustFliter(const float *pos_in, float *pos_out, float *flag_out,
        const float valid_thresholds, const float thresholds[], const float diff_thresholds[],
        const int count_thresholds[], float left_right_threshold, int rows, int cols, int region_len);

private:
    void calculate_comp_pos(float* flag_out, float* comp_pos_out, const int* region_array, 
                           float left_right_threshold, int rows, int cols);
    int count_valid_neighbors(const float neighborhood[NEIGHBORHOOD_SIZE][NEIGHBORHOOD_SIZE],
                             float center, float threshold, 
                             const float neighborhood_flag[NEIGHBORHOOD_SIZE][NEIGHBORHOOD_SIZE]);
    
    
};
