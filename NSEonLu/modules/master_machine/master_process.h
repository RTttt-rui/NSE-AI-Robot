#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h" // UART模式仍保留；USB CDC模式下VisionInit传NULL

typedef enum
{
    COLOR_NONE = 0,
    COLOR_BLUE = 1,
    COLOR_RED = 2,
} Enemy_Color_e;

typedef enum
{
    VISION_MODE_AIM = 0,
    VISION_MODE_SMALL_BUFF = 1,
    VISION_MODE_BIG_BUFF = 2,
} Work_Mode_e;

typedef enum
{
    BULLET_SPEED_NONE = 0,
    BIG_AMU_10 = 10,
    SMALL_AMU_15 = 15,
    BIG_AMU_16 = 16,
    SMALL_AMU_18 = 18,
    SMALL_AMU_30 = 30,
} Bullet_Speed_e;

#define VISION_SP_HEAD_0 0x53u
#define VISION_SP_HEAD_1 0x50u
#define VISION_SP_WIRE_ANGLE_IS_RAD 1
#define VISION_DMA_RECV_SIZE 255u
#define VISION_DEFAULT_BULLET_SPEED_MPS 23.0f

typedef enum
{
    VISION_SP_MODE_IDLE = 0,
    VISION_SP_MODE_AIM = 1,
    VISION_SP_MODE_SMALL_BUFF = 2,
    VISION_SP_MODE_BIG_BUFF = 3,
} Vision_SP_Mode_e;

typedef enum
{
    VISION_RX_MODE_IDLE = 0,
    VISION_RX_MODE_CONTROL = 1,
    VISION_RX_MODE_CONTROL_AND_FIRE = 2,
} Vision_Rx_Mode_e;

#pragma pack(push, 1)

/* 下位机 -> 视觉，固定43字节。协议字段使用弧度制。 */
typedef struct
{
    uint8_t header[2];
    uint8_t mode;
    float q[4];
    float yaw;
    float yaw_vel;
    float pitch;
    float pitch_vel;
    float bullet_speed;
    uint16_t bullet_count;
    uint16_t checksum;
} Vision_Send_s;

/* 视觉 -> 下位机，固定29字节。协议字段使用弧度制。 */
typedef struct
{
    uint8_t header[2];
    uint8_t mode;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint16_t checksum;
} Vision_Recv_s;

#pragma pack(pop)

/* 解码后的运行时数据保持自然对齐，禁止把 packed 线帧直接交给 FPU；
 * 线帧仍使用 Vision_Recv_s 的 29 字节布局。 */
typedef struct
{
    uint8_t mode;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
} Vision_Recv_Data_s;

/* 板内事件元数据，不进入29字节视觉线协议；与帧使用同一顺序锁。 */
typedef struct
{
    uint32_t sequence;
    uint32_t rx_tick_ms;
} Vision_Fire_Event_s;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(Vision_Send_s) == 43, "Vision_Send_s must be 43 bytes");
_Static_assert(sizeof(Vision_Recv_s) == 29, "Vision_Recv_s must be 29 bytes");
_Static_assert(sizeof(Vision_Recv_Data_s) == 28, "Vision_Recv_Data_s alignment mismatch");
#endif

#define VISION_RECV_SIZE ((uint8_t)sizeof(Vision_Recv_s))
#define VISION_SEND_SIZE ((uint8_t)sizeof(Vision_Send_s))

extern volatile uint32_t vision_debug_rx_callback_cnt;
extern volatile uint32_t vision_debug_header_fail_cnt;
extern volatile uint32_t vision_debug_crc_fail_cnt;
extern volatile uint32_t vision_debug_mode_fail_cnt;
extern volatile uint32_t vision_debug_value_fail_cnt;
extern volatile uint32_t vision_debug_overflow_cnt;
extern volatile uint32_t vision_debug_parse_ok_cnt;
extern volatile uint8_t vision_debug_last_header;
extern volatile uint8_t vision_debug_last_flags;
extern volatile uint8_t vision_debug_last_mode;
extern volatile float vision_debug_last_x;
extern volatile float vision_debug_last_y;
extern volatile float vision_debug_last_z;
extern volatile float vision_debug_last_yaw;
extern volatile uint32_t vision_debug_tx_attempt_cnt;
extern volatile uint32_t vision_debug_tx_send_cnt;
extern volatile uint32_t vision_debug_tx_busy_skip_cnt;
extern volatile uint32_t vision_debug_tx_null_skip_cnt;

/**
 * @brief 初始化视觉通信
 * @param comm_handle UART模式下传串口handle；USB CDC模式下传NULL
 */
Vision_Recv_Data_s *VisionInit(void *comm_handle);
void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, float bullet_speed);
/* 低层打包接口：yaw/pitch/roll 为度，速度为度/秒；quaternion 为已完成
 * 安装/世界系对齐的云台体->世界 q(wxyz)，q 无单位，只有角度/速度转弧度。 */
void VisionSetAltitude(float yaw, float pitch, float roll, float yaw_vel,
                       float pitch_vel, const float quaternion[4]);
/* 本车正常发送入口：输入原始 INS q(wxyz) 和 IMU 体系 gyro(rad/s)，
 * 在接口层完成固定安装转换、提取角度/角速度，然后按 SP 协议打包。 */
void VisionSetIMUAltitude(const float imu_quaternion[4], const float imu_gyro[3]);
void VisionSend(void);
uint8_t VisionIsOnline(void);
/**
 * @brief 安全复制一帧完整视觉数据，避免控制任务读到串口回调正在改写的半帧数据
 * @param snapshot 输出的视觉数据副本
 * @param frame_id 输出的有效帧编号；每收到一帧CRC正确的数据加1，可传NULL
 * @return 1=复制成功，0=传入的snapshot为空
 */
uint8_t VisionGetSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id);
/* 来源eabc876：与帧数据/序号一致复制的本机HAL接收时间(ms)，可传NULL。
 * 不是曝光时间；原快照接口与29字节接收线协议保持兼容。 */
uint8_t VisionGetTimedSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id,
                             uint32_t *rx_tick_ms);

/* 同时取得最近一次进入mode=2的事件；后续mode=1不会覆盖该事件。 */
uint8_t VisionGetFireSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id,
                            uint32_t *rx_tick_ms, Vision_Fire_Event_s *fire_event);


#endif
