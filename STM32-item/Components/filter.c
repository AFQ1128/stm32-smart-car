#include "filter.h"

/*
指数加权滤波 (EWMA)：对历史数据按指数衰减权重平滑。
alpha 为平滑因子(0~1)，越小越平滑但响应越慢。
*/
double filter_ewma(double current_val)
{
    static double distance_filtered = 0.0;
    const double alpha = 0.2;
    if (distance_filtered == 0.0)
        distance_filtered = current_val;
    else
        distance_filtered = alpha * current_val + (1.0 - alpha) * distance_filtered;
    return distance_filtered;
}

/*
滑动窗均值滤波 (Moving Average)：固定大小缓冲区，新数据覆盖最旧数据，
取窗口平均值，适合去除随机噪声。
*/
double filter_moving_average(double current_val)
{
#define MA_SIZE 5
    static double buffer[MA_SIZE] = {0};
    static uint8_t index = 0;
    buffer[index] = current_val;
    index = (index + 1) % MA_SIZE;
    double sum = 0.0;
    for (uint8_t i = 0; i < MA_SIZE; i++)
        sum += buffer[i];
    return sum / MA_SIZE;
}

/*
滑动窗中值滤波 (Median)：窗口内取中位数，对偶发的极端值（尖峰噪声）抑制很好。
*/
double filter_moving_median(double current_val)
{
#define MEDIAN_SIZE 5
    static double buffer[MEDIAN_SIZE] = {0};
    static uint8_t index = 0;
    buffer[index] = current_val;
    index = (index + 1) % MEDIAN_SIZE;

    double temp[MEDIAN_SIZE];
    for (uint8_t i = 0; i < MEDIAN_SIZE; i++)
        temp[i] = buffer[i];

    /* 冒泡排序：双重 for 逐对比较交换，排序后取中间值 */
    for (uint8_t i = 0; i < MEDIAN_SIZE - 1; i++)
        for (uint8_t j = 0; j < MEDIAN_SIZE - i - 1; j++)
            if (temp[j] > temp[j + 1])
            {
                double t = temp[j];
                temp[j] = temp[j + 1];
                temp[j + 1] = t;
            }
    return temp[MEDIAN_SIZE / 2];
}

