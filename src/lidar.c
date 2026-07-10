#include "lidar.h"
#include <math.h>

#ifdef _WIN32
    #include <winsock2.h>
    #include <ws2tcpip.h>
    #define socklen_t int
#else
    #include <sys/socket.h>
    #include <netinet/in.h>
    #include <arpa/inet.h>
    #include <sys/un.h>
#endif

#include <memory.h>
#include <stdlib.h>
#include <unistd.h>
#include "log.h"

int g_bottom_sock_fd = -1;
int g_side_sock_fd = -1;
const int package_size = 1212;
const int g_circle_5hz = 4000;
const int g_circle_10hz = 2000;
const int g_circle_20hz = 1000;

bool g_50_no = 0;
bool g_bottom_50_flag = false; //前方50厘米有物体的标识
bool g_bottom_100_flag = false; //前方100厘米有物体的标识
bool g_bottom_200_flag = false; //前方200厘米有物体的标识

bool g_bottom_front_50_flag = false;
bool g_bottom_back_50_flag = false;
bool g_bottom_left_50_flag = false;
bool g_bottom_right_50_flag = false;

bool g_side_up_50_flag = false;
bool g_side_100_flag = false;
bool g_side_200_flag = false;
bool g_side_down_50_flag = false;

extern FILE *g_p_radar_file;
bool bindBottomLidar(char *ip, int port)
{
    g_bottom_sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_bottom_sock_fd < 0)
    {
        printf("create socket failed!\n");
        return false;
    }
    else
    {
        printf("g_bottom_sock_fd:%d\n", g_bottom_sock_fd);
    }

    struct sockaddr_in info;
    memset(&info, 0, sizeof(info));
    info.sin_family = AF_INET;
    info.sin_port = htons(port);
    info.sin_addr.s_addr = inet_addr(ip);
    // if (inet_pton(ip, &info.sin_addr.s_addr) <= 0)
    // {
    //     printf("Invalid address\n");
    //     return false;
    // }

    if (bind(g_bottom_sock_fd, (struct sockaddr*)&info, sizeof(info)) < 0 )
    {
        printf("Bind failed!\n");
        return false;
    }
    return true;
}

bool bindLeftSideLidar(char *ip, int port)
{
#ifdef _WIN32
    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(1,1), &wsaData) == SOCKET_ERROR) 
    {
        printf ("Error initialising WSA.\n");
        return false;
    }
#endif

    g_side_sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_side_sock_fd < 0)
    {
        printf("create socket failed!\n");
        return false;
    }

    struct sockaddr_in info;
    memset(&info, 0, sizeof(info));
    info.sin_family = AF_INET;
    info.sin_port = htons(port);
    info.sin_addr.s_addr = inet_addr(ip);
    // if (inet_aton(ip, &info.sin_addr.s_addr) <= 0)
    // {
    //     printf("Invalid address\n");
    //     return false;
    // }

    if (bind(g_side_sock_fd, (struct sockaddr*)&info, sizeof(info)) < 0 )
    {
        printf("Bind failed!\n");
        return false;
    }
    return true;
}

// Bottom Lidar detect rules
bool collision_detect_bottom(struct channel_data* ptr, enum Judge_Dir moveDir, double near_distance)
{
    if (fabs(ptr->distance - .0) <= 0.00001 || ptr->intensity == 0)
    {
        //printf("detect_bottom false\n");
        return false;
    }
    //if (ptr->azimuth >=170.0 && ptr->azimuth <= 190.0 && ptr->intensity>10)
    //printf("distance %f,intensity %d,azimuth %f\n",ptr->distance,ptr->intensity,ptr->azimuth);
    switch (moveDir)
    {
        case FRONT_DIR:
        {
            //±¨¾¯ÇøÓò£ºyÖá¸º·½Ïò£¬Ë®Æ½½Ç¶È 135¡ã-225¡ã Ë³Ê±Õë×ª
            //write_log(g_p_radar_file, "%s,%f\n", "collision_detect_bottom",ptr->distance);
            //if (ptr->azimuth >=135.0 && ptr->azimuth <= 225.0 && ptr->distance < near_distance)
            if (ptr->azimuth >=160.0 && ptr->azimuth <= 200.0 && ptr->distance < near_distance)
            {  
                return true;
            }
        }
        break;

        case BACK_DIR:
        {
            //±¨¾¯ÇøÓò£ºyÖáÕý·½Ïò£¬Ë®Æ½½Ç¶È 315¡ã-45¡ã  Ë³Ê±Õë×ª
            if (ptr->azimuth >= 0 && ptr->azimuth <= 45 && ptr->distance < near_distance)
            {
                return true;
            }

            if (ptr->azimuth >= 315 && ptr->azimuth <= 360 && ptr->distance < near_distance)
            {
                return true;
            }
        }
        break;

        case LEFT_DIR:
        {
            //±¨¾¯ÇøÓò£ºxÖáÕý·½Ïò£¬Ë®Æ½½Ç¶È 45¡ã-135¡ã  Ë³Ê±Õë×ª
            if (ptr->azimuth >= 90 && ptr->azimuth <= 135 && ptr->distance < near_distance)
            {
                return true;
            }
        }
        break;
        
        case RIGHT_DIR:
        {
            //±¨¾¯ÇøÓò£ºxÖá¸º·½Ïò£¬Ë®Æ½½Ç¶È 225¡ã-315¡ã  Ë³Ê±Õë×ª
            if (ptr->azimuth >= 245 && ptr->azimuth <= 295 && ptr->distance < near_distance)
            {
                return true;
            }
        }
        break;

        default:
        break;
    }
    return false;
}

// Side Lidar detect rules only top and bottom
bool collision_detect_side(struct channel_data* ptr, enum Judge_Dir moveDir, double near_distance)
{   
    if (fabs(ptr->distance - .0) <= 0.00001 || ptr->intensity == 0)
    {
        return false;
    }
    
    switch (moveDir)
    {
        case DOWN_DIR:
        {
            //±¨¾¯ÇøÓò£ºxÖá¸º·½Ïò£¬Ë®Æ½½Ç¶È 225¡ã-315¡ã  Ë³Ê±Õë×ª
            if (ptr->azimuth >= 225 && ptr->azimuth <= 315 && ptr->distance < 0.5)
            {
                return true;//±¨¾¯ÇøÓò£ºxÖáÕý·½Ïò£¬Ë®Æ½½Ç¶È 45¡ã-135¡ã  Ë³Ê±Õë×ª
            }
        }
        break;

        case UP_DIR:
        {
            //±¨¾¯ÇøÓò£ºxÖáÕý·½Ïò£¬Ë®Æ½½Ç¶È 45¡ã-135¡ã  Ë³Ê±Õë×ª
            if (ptr->azimuth >= 45 && ptr->azimuth <= 135 && ptr->distance < 0.5)
            {
                return true;
            }
        }
        break;

        default:
        break;
    }
    return false;
}


int bottom_detectObj(enum Judge_Dir didr, double near_distance, int lidar_pos)
{
    //printf("detect.....\n");
    bool front_mark = false;
    bool back_mark = false; 
    bool left_mark = false;
    bool right_mark = false;
    
    char buf[1212] = {0};
    int receive_count = 0;
    //one circle
    for (int i = 0; i < g_circle_20hz; ++i)
    {
        receive_count = 0;
        memset(buf, 0, sizeof(char) * package_size);
        //È·±£½ÓÊÕÍêÕûÊý¾Ý°ü
        while (receive_count < package_size)
        {
            int length = 0;
            if (lidar_pos == 0)
                length = recvfrom(g_bottom_sock_fd, buf + receive_count, package_size - receive_count, 0, NULL, NULL);
            else if (lidar_pos == 1)
                length = recvfrom(g_side_sock_fd, buf + receive_count, package_size - receive_count, 0, NULL, NULL);
            if (length < 0)
            {
                printf("½ÓÊÕÎª0£¬µÈ´ýÏÂÒ»´Î\n");
                continue;
            }   
            receive_count += length;
        }

        //Êý¾Ý°ü
        char data_buff[1200] = { 0 };
        memcpy(data_buff, buf, sizeof(char) * 1200);

        double azimuth_interval = .0;
        for (int j = 0; j < 12; ++j)
        {
            int start = j * 100;

            //blockData ff ee¿ªÍ·
            if ((data_buff[start] & 0xff) != 0xff && (data_buff[start + 1] & 0xff) != 0xee)
            {
                printf("Block Data Êý¾ÝÍ·ÅÐ¶Ïff ee Ê§°Ü!\n"); 
                return -1;
            }

            int a4 = ((data_buff[start + 3] & 0xff) << 8) +  (data_buff[start + 2] & 0xff);
            double azimuth = a4 * 0.01;
            //À×´ïÔÈËÙ£¬Êý¾Ý¿éÃ¿¸öÍ¨µÀ·¢¹âÊ±¼äÏàÍ¬£¬Ã¿¸öÊý¾Ý¿é¶¼ÊÇ32¸öÍ¨µÀ£¬¿ÉÈÏÎª Ë®Æ½½Ç²åÖµÔÚµ±Ç°FrameÖÐÊÇÏàÍ¬µÄ£¬¼ÆËã²åÖµ
            if (j == 0)
            {
                double next_azimuth = ((data_buff[start + 100 + 3] & 0xff) * 256 + (data_buff[start + 100 + 2] & 0xff)) * 0.01;
                azimuth_interval = (next_azimuth - azimuth) / 32.0;
            }
            //std::cout << "Block" << i + 1 << ": azimuth-- " << azimuth;

            start += 4;
            struct channel_data datas[32];
            for (int k = 15; k < 32; ++k)
            {
                //¾àÀë
                datas[k].distance = ((data_buff[start + k * 3] & 0xff) + (data_buff[start + k * 3 + 1] & 0xff) * 256) * 0.004;
                datas[k].intensity = data_buff[start + k * 3 + 2] & 0xff;
                datas[k].channel_no = k > 15 ? 32 - k : k;
                datas[k].azimuth = azimuth + azimuth_interval * k;

                //test
                //if (datas[k].intensity == 255)
                //{
                //    printf("ÐÅµÀ%02d: ¾àÀë%2.4f, Ë®Æ½½Ç%3.4f£¬·´ÉäÂÊ%03d, Frame%03d\n", k, datas[k].distance, datas[k].azimuth, datas[k].intensity, i);
                //}

                //¸ù¾Ý¹æÔò¹ýÂËÊý¾Ý ¾àÀëºÍ½Ç¶È£¬ÏÈÅÐ¶ÏË®Æ½½Ç¶È£¬ÒÔÏÂÊÇ²âÊÔº¯Êý£¬Êµ¼Ê½Ó¿Ú¸ù¾ÝÒÆ¶¯·½ÏòºÍ¾àÀë
                // detect horizental angle 0 line
                if (k == 31)
                {
                    bool res = false;

                        
                    if (lidar_pos == 0)
                    {
                        if(front_mark == false)
                        {
                            //res = collision_detect_bottom(&datas[k], FRONT_DIR, near_distance);
                            res = collision_detect_bottom(&datas[k], FRONT_DIR, 1.8);//傅鑫改.20231102改为1.7
                            if (res)
                            {
                                //printf("%d信道%02d: 距离%2.4f, 水平角%3.4f反射率%03d, Frame%03d 在指定距离%2.4f内有障碍\n", lidar_pos,k, datas[k].distance, datas[k].azimuth, datas[k].intensity, i, near_distance);
                                front_mark = true;
                                g_bottom_front_50_flag = front_mark;
                                write_log(g_p_radar_file, "%s\n", "collision_detect_bottom front true");
                                //return 1;
                            }
                        }
                        if(back_mark == false)
                        {
                            res = collision_detect_bottom(&datas[k], BACK_DIR, near_distance);
                            if (res)
                            {                       
                                back_mark = true;
                                g_bottom_back_50_flag = back_mark;
                                write_log(g_p_radar_file, "%s\n", "collision_detect_bottom back true");
                                //return 1;
                            }                           
                        }
                        if(left_mark == false)
                        {
                            //res = collision_detect_bottom(&datas[k], LEFT_DIR, near_distance);
                            res = collision_detect_bottom(&datas[k], LEFT_DIR, 1.2);//傅鑫改
                            if (res)
                            {                       
                                left_mark = true;
                                g_bottom_left_50_flag = left_mark;
                                write_log(g_p_radar_file, "%s\n", "collision_detect_bottom left true");
                                //return 1;
                            }                           
                        }
                        if(right_mark == false)
                        {
                            //res = collision_detect_bottom(&datas[k], RIGHT_DIR, near_distance);
                            res = collision_detect_bottom(&datas[k], RIGHT_DIR, 1.2);//傅鑫改
                            if (res)
                            {                       
                                right_mark = true;
                                g_bottom_right_50_flag = right_mark;
                                write_log(g_p_radar_file, "%s\n", "collision_detect_bottom right true");
                                //return 1;
                            }                           
                        }                        
                        if(front_mark && back_mark && left_mark && right_mark)
                        {                           
                            return 1;
                        }
                    }    
                }
                // detect all line
            }
        }
    }
    g_bottom_front_50_flag = front_mark;
    g_bottom_back_50_flag = back_mark;
    g_bottom_left_50_flag = left_mark;
    g_bottom_right_50_flag = right_mark;
    write_log(g_p_radar_file, "%s front %d,back %d,left %d,right %d\n", "collision_detect_bottom update",front_mark,back_mark,left_mark,right_mark);
    return 0;
}

int side_detectObj(enum Judge_Dir didr, double near_distance, int lidar_pos)
{
    //printf("detect.....\n");
    bool up_mark = false;
    bool down_mark = false; 
    
    char buf[1212] = {0};
    int receive_count = 0;
    //one circle
    for (int i = 0; i < g_circle_20hz; ++i)
    {
        receive_count = 0;
        memset(buf, 0, sizeof(char) * package_size);
        //È·±£½ÓÊÕÍêÕûÊý¾Ý°ü
        while (receive_count < package_size)
        {
            int length = 0;
            if (lidar_pos == 0)
                length = recvfrom(g_bottom_sock_fd, buf + receive_count, package_size - receive_count, 0, NULL, NULL);
            else if (lidar_pos == 1)
                length = recvfrom(g_side_sock_fd, buf + receive_count, package_size - receive_count, 0, NULL, NULL);
            if (length < 0)
            {
                printf("½ÓÊÕÎª0£¬µÈ´ýÏÂÒ»´Î\n");
                continue;
            }   
            receive_count += length;
        }

        //Êý¾Ý°ü
        char data_buff[1200] = { 0 };
        memcpy(data_buff, buf, sizeof(char) * 1200);

        double azimuth_interval = .0;
        for (int j = 0; j < 12; ++j)
        {
            int start = j * 100;

            //blockData ff ee¿ªÍ·
            if ((data_buff[start] & 0xff) != 0xff && (data_buff[start + 1] & 0xff) != 0xee)
            {
                printf("Block Data Êý¾ÝÍ·ÅÐ¶Ïff ee Ê§°Ü!\n"); 
                return -1;
            }

            int a4 = ((data_buff[start + 3] & 0xff) << 8) +  (data_buff[start + 2] & 0xff);
            double azimuth = a4 * 0.01;
            //À×´ïÔÈËÙ£¬Êý¾Ý¿éÃ¿¸öÍ¨µÀ·¢¹âÊ±¼äÏàÍ¬£¬Ã¿¸öÊý¾Ý¿é¶¼ÊÇ32¸öÍ¨µÀ£¬¿ÉÈÏÎª Ë®Æ½½Ç²åÖµÔÚµ±Ç°FrameÖÐÊÇÏàÍ¬µÄ£¬¼ÆËã²åÖµ
            if (j == 0)
            {
                double next_azimuth = ((data_buff[start + 100 + 3] & 0xff) * 256 + (data_buff[start + 100 + 2] & 0xff)) * 0.01;
                azimuth_interval = (next_azimuth - azimuth) / 32.0;
            }
            //std::cout << "Block" << i + 1 << ": azimuth-- " << azimuth;

            start += 4;
            struct channel_data datas[32];
            for (int k = 0; k < 15; ++k)
            {
                //¾àÀë
                datas[k].distance = ((data_buff[start + k * 3] & 0xff) + (data_buff[start + k * 3 + 1] & 0xff) * 256) * 0.004;
                datas[k].intensity = data_buff[start + k * 3 + 2] & 0xff;
                datas[k].channel_no = k > 15 ? 32 - k : k;
                datas[k].azimuth = azimuth + azimuth_interval * k;

                //test
                //if (datas[k].intensity == 255)
                //{
                //    printf("ÐÅµÀ%02d: ¾àÀë%2.4f, Ë®Æ½½Ç%3.4f£¬·´ÉäÂÊ%03d, Frame%03d\n", k, datas[k].distance, datas[k].azimuth, datas[k].intensity, i);
                //}

                //¸ù¾Ý¹æÔò¹ýÂËÊý¾Ý ¾àÀëºÍ½Ç¶È£¬ÏÈÅÐ¶ÏË®Æ½½Ç¶È£¬ÒÔÏÂÊÇ²âÊÔº¯Êý£¬Êµ¼Ê½Ó¿Ú¸ù¾ÝÒÆ¶¯·½ÏòºÍ¾àÀë
                // detect horizental angle 0 line
                if (k == 1 || k == 17)
                {
                    bool res = false;
                    if (lidar_pos == 0) 
                    {
                        res = collision_detect_bottom(&datas[k], didr, near_distance);
                        if (res)
                        {
                            //printf("%d信道%02d: 距离%2.4f, 水平角%3.4f反射率%03d, Frame%03d 在指定距离%2.4f内有障碍\n", lidar_pos,k, datas[k].distance, datas[k].azimuth, datas[k].intensity, i, near_distance);
                            return 1;
                        }
                    }
                        
                    else if (lidar_pos == 1)
                    {
                        if(up_mark == false)
                        {
                            res = collision_detect_side(&datas[k], UP_DIR, near_distance);
                            if (res)
                            {
                                //printf("%d信道%02d: 距离%2.4f, 水平角%3.4f反射率%03d, Frame%03d 在指定距离%2.4f内有障碍\n", lidar_pos,k, datas[k].distance, datas[k].azimuth, datas[k].intensity, i, near_distance);
                                up_mark = true;
                                g_side_up_50_flag = up_mark;
                                write_log(g_p_radar_file, "%s\n", "collision_detect_side up true");
                                //return 1;
                            }
                        }
                        if(down_mark == false)
                        {
                            res = collision_detect_side(&datas[k], DOWN_DIR, near_distance);
                            if (res)
                            {                       
                                down_mark = true;
                                g_side_down_50_flag = down_mark;
                                write_log(g_p_radar_file, "%s\n", "collision_detect_side down true");
                                //return 1;
                            }                           
                        }
                        if(up_mark && down_mark)
                        {                           
                            return 1;
                        }
                    }    
                }
                // detect all line
            }
        }
    }
    g_side_up_50_flag = up_mark;
    g_side_down_50_flag = down_mark;
    write_log(g_p_radar_file, "%s up %d,down %d\n", "collision_detect_side update",up_mark,down_mark);
    return 0;
}

void* bottomDetect(void* param)
{
    struct lidar_detect* ptr = (struct lidar_detect*)param;
    while(true)
    {
      ptr->detect_result = bottom_detectObj(ptr->move_dir, ptr->near_distance, ptr->lidar_pos);
      //ptr->detect_result = bottom_detectObj(ptr->move_dir, 1.2, ptr->lidar_pos); //雷达距离调整，傅鑫加
    }
      
    return NULL;
}

void* sideDetect(void* param)
{
    struct lidar_detect* ptr = (struct lidar_detect*)param;
    while(true)
    {
      ptr->detect_result = side_detectObj(ptr->move_dir, ptr->near_distance, ptr->lidar_pos);
      //if(ptr->detect_result==1)
      //{
        //g_side_up_50_flag = true;
        //write_log(g_p_radar_file, "%s\n", "collision_detect_side true");
      //}
      //else if(ptr->detect_result==0)
      //{
        //g_side_up_50_flag = false;
        //write_log(g_p_radar_file, "%s\n", "collision_detect_side false");
      //}
    }
      

    return NULL;
}
