#include "app_sensor.h"
#include "bsp_ultrasonic.h"
#include "app_monitor.h"
double distances_radar[11];     // 11 个角度的雷达距离缓存

/* 在某角度测 5 次，冒泡排序取中位数，写入雷达缓存 */
void update_radar(uint8_t index)
{
    double samples[5];
    for (int i = 0; i < 5; i++)
    {
        samples[i] = measure_distance();
    }
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4 - i; j++)
            if (samples[j] > samples[j + 1])
            {
                double temp = samples[j];
                samples[j] = samples[j + 1];
                samples[j + 1] = temp;
            }
    distances_radar[index] = samples[2];   // 取中位数
}

/* 打印 11 个角度距离（分段 print，避免超过缓冲区） */
void print_radar_results(void)
{
    print("Radar(cm):%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,\r\n",
          (int)distances_radar[0],  (int)distances_radar[1],  (int)distances_radar[2],
          (int)distances_radar[3],  (int)distances_radar[4],  (int)distances_radar[5],
          (int)distances_radar[6],  (int)distances_radar[7],  (int)distances_radar[8],
          (int)distances_radar[9],  (int)distances_radar[10]);
}

