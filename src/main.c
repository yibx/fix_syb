/*
 * src/main.c
 *
 * 程序入口：初始化日志、启动传感器线程和服务器线程，
 * 然后进入主事件循环，将采集到的机械臂事件交给 arm_state 模块处理。
 */
#include <stdio.h>
#include <stdlib.h>
#include <pthread.h>
#include <semaphore.h>
#include "lidar.h"
#include "arm_state.h"
#include "common.h"
#include "server.h"
#include "log.h"

/* 全局日志文件指针，在多个模块之间共享 */
FILE *g_p_file;
FILE *g_p_radar_file;

int main()
{
    pthread_t thread_id1, thread_id2, thread_serv;
    struct lidar_detect parameters1;
    struct lidar_detect parameters2;
    char log_name[256] = {0};

    get_log_name(log_name);
    printf("log file name is:%s\n", log_name);
    g_p_file = fopen(log_name, "w");
    if (g_p_file == NULL)
    {
        perror("fail to create log");
        return EXIT_FAILURE;
    }

    get_radar_log_name(log_name);
    g_p_radar_file = fopen(log_name, "w");
    if (g_p_radar_file == NULL)
    {
        perror("fail to create radar log");
        fclose(g_p_file);
        return EXIT_FAILURE;
    }

    /* 启动底部激光雷达线程 */
    if (bindBottomLidar("192.168.1.102", 2368))
    {
        parameters1.lidar_pos = 0;
        parameters1.move_dir = FRONT_DIR;
        parameters1.near_distance = 2;
        parameters1.detect_result = false;
        pthread_create(&thread_id1, NULL, bottomDetect, &parameters1);
    }
    else
    {
        fprintf(stderr, "connect bottom lidar failed!\n");
    }

    /* 启动侧面激光雷达线程 */
    if (bindLeftSideLidar("192.168.1.102", 2370))
    {
        parameters2.lidar_pos = 1;
        parameters2.move_dir = UP_DIR;
        parameters2.near_distance = 0.5;
        parameters2.detect_result = false;
        pthread_create(&thread_id2, NULL, sideDetect, &parameters2);
    }
    else
    {
        fprintf(stderr, "connect side lidar failed!\n");
    }

    /* 启动 TCP 服务器线程，用于接受远程命令 */
    pthread_create(&thread_serv, NULL, server, NULL);

    /* 初始化机械臂状态机和事件队列 */
    g_arm_state = arm_unknown_state;
    sem_init(&event_producer, 0, 1);
    sem_init(&event_customer, 0, 0);

    struct Arm_Event arm_event;

    /* 主循环：读取事件队列并交由 arm_state 状态机处理 */
    while (1)
    {
        get_event(&arm_event);
        handle_arm_event(&arm_event);
    }

    /* 这里的关闭操作目前不可达；程序通常在事件循环中永久运行 */
    fclose(g_p_file);
    fclose(g_p_radar_file);
    return EXIT_SUCCESS;
}
