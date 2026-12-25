/**
 * @file rm_referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "rm_referee.h"
#include "string.h"
#include "crc_ref.h"
#include "bsp_usart.h"
#include "task.h"
#include "daemon.h"
#include "bsp_log.h"
#include "cmsis_os.h"
#include <math.h>
static uint32_t state_at, heat_at, speed_at;
static uint16_t heat_sequence;
static uint8_t seen_groups;

#define RE_RX_BUFFER_SIZE 255u // 裁判系统接收缓冲区大小

static USARTInstance *referee_usart_instance; // 裁判系统串口实例
static DaemonInstance *referee_daemon;		  // 裁判系统守护进程
static referee_info_t referee_info;			  // 裁判系统数据
static uint8_t referee_robot_state_valid;
static uint8_t referee_parse_buf[RE_RX_BUFFER_SIZE];
static uint16_t referee_parse_len;

static uint16_t JudgeExpectedLength(uint16_t cmd_id)
{
	switch (cmd_id)
	{
	case ID_game_state: return LEN_game_state;
	case ID_game_result: return LEN_game_result;
	case ID_game_robot_survivors: return LEN_game_robot_HP;
	case ID_event_data: return LEN_event_data;
	case ID_supply_projectile_action: return LEN_supply_projectile_action;
	case ID_game_robot_state: return LEN_game_robot_state;
	case ID_power_heat_data: return LEN_power_heat_data;
	case ID_game_robot_pos: return LEN_game_robot_pos;
	case ID_buff_musk: return LEN_buff_musk;
	case ID_aerial_robot_energy: return LEN_aerial_robot_energy;
	case ID_robot_hurt: return LEN_robot_hurt;
	case ID_shoot_data: return LEN_shoot_data;
	case ID_student_interactive: return LEN_receive_data;
	default: return 0;
	}
}

uint8_t RefereeGetNavigationStatus(Navigation_Referee_Status_s *status)
{
	if (status == NULL)
		return 0;

	taskENTER_CRITICAL();
	if (!referee_robot_state_valid || referee_daemon == NULL || !DaemonIsOnline(referee_daemon))
	{
		taskEXIT_CRITICAL();
		return 0;
	}
	status->hp = (float)referee_info.GameRobotState.current_HP;
	status->self_status = referee_info.GameRobotState.current_HP > 0;
	status->is_recover = referee_info.BuffMusk.recovery_buff != 0;
	status->is_defence = referee_info.BuffMusk.defence_buff != 0;
	status->zone_status = 0; // 场地事件位到 zone_status 的映射尚未约定
	taskEXIT_CRITICAL();
	return 1;
}

/**
 * @brief  读取裁判数据,中断中读取保证速度
 * @param  buff: 读取到的裁判系统原始数据
 * @retval 是否对正误判断做处理
 * @attention  在此判断帧头和CRC校验,无误再写入数据，不重复判断帧头
 */
static void JudgeReadData(uint8_t *buff)
{
	uint16_t judge_length; // 统计一帧数据长度
	if (buff == NULL)	   // 空数据包，则不作任何处理
		return;

	// 写入帧头数据(5-byte),用于判断是否开始存储裁判数据
	memcpy(&referee_info.FrameHeader, buff, LEN_HEADER);

	// 判断帧头数据(0)是否为0xA5
	if (buff[SOF] == REFEREE_SOF)
	{
		// 帧头CRC8校验
		if (Verify_CRC8_Check_Sum(buff, LEN_HEADER) == TRUE)
		{
			// 统计一帧数据长度(byte),用于CR16校验
			judge_length = buff[DATA_LENGTH] + LEN_HEADER + LEN_CMDID + LEN_TAIL;
			// 帧尾CRC16校验
			if (Verify_CRC16_Check_Sum(buff, judge_length) == TRUE)
			{
				// 2个8位拼成16位int
				referee_info.CmdID = (buff[6] << 8 | buff[5]);
				if (referee_info.FrameHeader.DataLength != JudgeExpectedLength(referee_info.CmdID))
					return;
				// 解析数据命令码,将数据拷贝到相应结构体中(注意拷贝数据的长度)
				// 第8个字节开始才是数据 data=7
				switch (referee_info.CmdID)
				{
				case ID_game_state: // 0x0001
					memcpy(&referee_info.GameState, (buff + DATA_Offset), LEN_game_state);
					break;
				case ID_game_result: // 0x0002
					memcpy(&referee_info.GameResult, (buff + DATA_Offset), LEN_game_result);
					break;
				case ID_game_robot_survivors: // 0x0003
					memcpy(&referee_info.GameRobotHP, (buff + DATA_Offset), LEN_game_robot_HP);
					break;
				case ID_event_data: // 0x0101
					memcpy(&referee_info.EventData, (buff + DATA_Offset), LEN_event_data);
					break;
				case ID_supply_projectile_action: // 0x0102
					memcpy(&referee_info.SupplyProjectileAction, (buff + DATA_Offset), LEN_supply_projectile_action);
					break;
				case ID_game_robot_state: // 0x0201
					memcpy(&referee_info.GameRobotState, (buff + DATA_Offset), LEN_game_robot_state);
					referee_robot_state_valid = 1;
                    state_at=HAL_GetTick();seen_groups|=BP_REF_STATE;
					break;
				case ID_power_heat_data: // 0x0202
					memcpy(&referee_info.PowerHeatData, (buff + DATA_Offset), LEN_power_heat_data);
                    heat_at=HAL_GetTick();heat_sequence++;seen_groups|=BP_REF_HEAT;
					break;
				case ID_game_robot_pos: // 0x0203
					memcpy(&referee_info.GameRobotPos, (buff + DATA_Offset), LEN_game_robot_pos);
					break;
				case ID_buff_musk: // 0x0204
					memcpy(&referee_info.BuffMusk, (buff + DATA_Offset), LEN_buff_musk);
					break;
				case ID_aerial_robot_energy: // 0x0205
					memcpy(&referee_info.AerialRobotEnergy, (buff + DATA_Offset), LEN_aerial_robot_energy);
					break;
				case ID_robot_hurt: // 0x0206
					memcpy(&referee_info.RobotHurt, (buff + DATA_Offset), LEN_robot_hurt);
					break;
				case ID_shoot_data: // 0x0207
					memcpy(&referee_info.ShootData, (buff + DATA_Offset), LEN_shoot_data);
                    speed_at=HAL_GetTick();seen_groups|=BP_REF_SPEED;
					break;
				case ID_student_interactive: // 0x0301   syhtodo接收代码未测试
					memcpy(&referee_info.ReceiveData, (buff + DATA_Offset), LEN_receive_data);
					break;
				}
			}
		}
	}
}

/* DMA idle callbacks can contain partial or multiple referee frames. */
static void RefereeParseBuffered(void)
{
	while (referee_parse_len != 0)
	{
		if (referee_parse_buf[0] != REFEREE_SOF ||
			(referee_parse_len >= LEN_HEADER && !Verify_CRC8_Check_Sum(referee_parse_buf, LEN_HEADER)))
		{
			memmove(referee_parse_buf, referee_parse_buf + 1, --referee_parse_len);
			continue;
		}
		if (referee_parse_len < LEN_HEADER)
			return;

		uint16_t data_len = (uint16_t)referee_parse_buf[1] | ((uint16_t)referee_parse_buf[2] << 8);
		if (data_len > RE_RX_BUFFER_SIZE - LEN_HEADER - LEN_CMDID - LEN_TAIL)
		{
			memmove(referee_parse_buf, referee_parse_buf + 1, --referee_parse_len);
			continue;
		}
		uint16_t frame_len = data_len + LEN_HEADER + LEN_CMDID + LEN_TAIL;
		if (referee_parse_len < frame_len)
			return;

		if (Verify_CRC16_Check_Sum(referee_parse_buf, frame_len))
		{
			JudgeReadData(referee_parse_buf);
			DaemonReload(referee_daemon);
			referee_parse_len -= frame_len;
			memmove(referee_parse_buf, referee_parse_buf + frame_len, referee_parse_len);
		}
		else
			memmove(referee_parse_buf, referee_parse_buf + 1, --referee_parse_len);
	}
}

/*裁判系统串口接收回调函数,解析数据 */
static void RefereeRxCallback()
{
	for (uint16_t i = 0; i < referee_usart_instance->recv_len; ++i)
	{
		/* 来源a61df64：原实现无RE_RX_BUFFER_SIZE边界检查，异常流或竞态下会越界写；当前满缓冲前先丢弃旧缓冲。 */
		if (referee_parse_len >= RE_RX_BUFFER_SIZE)
			referee_parse_len = 0;
		referee_parse_buf[referee_parse_len++] = referee_usart_instance->recv_buff[i];
		RefereeParseBuffered();
	}
}
// 裁判系统丢失回调函数,重新初始化裁判系统串口
static void RefereeLostCallback(void *arg)
{
	(void)arg;
	/* 来源a61df64：原实现在Daemon任务上下文无锁修改状态与referee_parse_len，与USART6 ISR竞态；当前用FreeRTOS临界区保护共享状态。 */
	taskENTER_CRITICAL();
	referee_robot_state_valid = 0;
    seen_groups=0;
	referee_parse_len = 0;
	memset(&referee_info.BuffMusk, 0, sizeof(referee_info.BuffMusk));
	taskEXIT_CRITICAL();
	USARTServiceInit(referee_usart_instance);
	LOGWARNING("[rm_ref] lost referee data");
}

/* 裁判系统通信初始化 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
    if(referee_usart_instance)return &referee_info; // CMD/Chassis/UI不得重复注册同一UART。
	USART_Init_Config_s conf;
	referee_robot_state_valid = 0;
    seen_groups=0;
	referee_parse_len = 0;
	conf.module_callback = RefereeRxCallback;
	conf.usart_handle = referee_usart_handle;
	conf.recv_buff_size = RE_RX_BUFFER_SIZE; // mx 255(u8)
	referee_usart_instance = USARTRegister(&conf);
    if(!referee_usart_instance)return NULL;

	Daemon_Init_Config_s daemon_conf = {
		.callback = RefereeLostCallback,
		.owner_id = referee_usart_instance,
		.reload_count = 30, // 0.3s没有收到数据,则认为丢失,重启串口接收
	};
	referee_daemon = DaemonRegister(&daemon_conf);

	return &referee_info;
}

/**
 * @brief 裁判系统数据发送函数
 * @param
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
	USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
	osDelay(115);
}

void RefereeGetBoardStatus(RefereeBoardStatus *out)
{
    /* 三类命令有不同刷新周期。以下期限只属于本组，任何其他合法帧都不能续期。
     * 供电位在此仅复制到字段；是否控制输出由应用决定，本轮按用户要求不使用。 */
    uint32_t now=HAL_GetTick();float speed;
    taskENTER_CRITICAL();
    memset(out,0,sizeof(*out));
    if((seen_groups&BP_REF_STATE)&&now-state_at<1000u){
        out->valid|=BP_REF_STATE;out->robot_id=referee_info.GameRobotState.robot_id;
        out->heat_limit=referee_info.GameRobotState.shooter_barrel_heat_limit;
        out->cooling=referee_info.GameRobotState.shooter_barrel_cooling_value;
        out->chassis_power_limit_w=referee_info.GameRobotState.chassis_power_limit;
        if(referee_info.GameRobotState.power_management_chassis_output)out->output_flags|=BP_OUTPUT_CHASSIS;
        if(referee_info.GameRobotState.power_management_gimbal_output)out->output_flags|=BP_OUTPUT_GIMBAL;
        if(referee_info.GameRobotState.power_management_shooter_output)out->output_flags|=BP_OUTPUT_SHOOTER;
    }
    /* 第一17mm枪管的真实热量；heat_seq只在接收0x0202时递增。 */
    if((seen_groups&BP_REF_HEAT)&&now-heat_at<300u){
        out->valid|=BP_REF_HEAT;out->heat=referee_info.PowerHeatData.shooter_17mm_1_barrel_heat;
        out->heat_seq=heat_sequence;
    }
    speed=referee_info.ShootData.bullet_speed;
    /* 0x0207是实际射击事件，并非周期心跳。无新事件时不伪造新弹速样本。 */
    if((seen_groups&BP_REF_SPEED)&&now-speed_at<2000u&&referee_info.ShootData.shooter_id==1&&
       referee_info.ShootData.bullet_type==1&&isfinite(speed)&&speed>0&&speed<655.35f){
        out->valid|=BP_REF_SPEED;out->bullet_speed_cms=(uint16_t)(speed*100.0f);
    }
    taskEXIT_CRITICAL();
}

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
/**
 * @file rm_referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "rm_referee.h"
#include "string.h"
#include "crc_ref.h"
#include "bsp_usart.h"
#include "task.h"
#include "daemon.h"
#include "bsp_log.h"
#include "cmsis_os.h"
#include <math.h>
static uint32_t state_at, heat_at, speed_at;
static uint16_t heat_sequence;
static uint8_t seen_groups;

#define RE_RX_BUFFER_SIZE 255u // 裁判系统接收缓冲区大小

static USARTInstance *referee_usart_instance; // 裁判系统串口实例
static DaemonInstance *referee_daemon;		  // 裁判系统守护进程
static referee_info_t referee_info;			  // 裁判系统数据
static uint8_t referee_robot_state_valid;
static uint8_t referee_parse_buf[RE_RX_BUFFER_SIZE];
static uint16_t referee_parse_len;

static uint16_t JudgeExpectedLength(uint16_t cmd_id)
{
	switch (cmd_id)
	{
	case ID_game_state: return LEN_game_state;
	case ID_game_result: return LEN_game_result;
	case ID_game_robot_survivors: return LEN_game_robot_HP;
	case ID_event_data: return LEN_event_data;
	case ID_supply_projectile_action: return LEN_supply_projectile_action;
	case ID_game_robot_state: return LEN_game_robot_state;
	case ID_power_heat_data: return LEN_power_heat_data;
	case ID_game_robot_pos: return LEN_game_robot_pos;
	case ID_buff_musk: return LEN_buff_musk;
	case ID_aerial_robot_energy: return LEN_aerial_robot_energy;
	case ID_robot_hurt: return LEN_robot_hurt;
	case ID_shoot_data: return LEN_shoot_data;
	case ID_student_interactive: return LEN_receive_data;
	default: return 0;
	}
}

uint8_t RefereeGetNavigationStatus(Navigation_Referee_Status_s *status)
{
	if (status == NULL)
		return 0;

	taskENTER_CRITICAL();
	if (!referee_robot_state_valid || referee_daemon == NULL || !DaemonIsOnline(referee_daemon))
	{
		taskEXIT_CRITICAL();
		return 0;
	}
	status->hp = (float)referee_info.GameRobotState.current_HP;
	status->self_status = referee_info.GameRobotState.current_HP > 0;
	status->is_recover = referee_info.BuffMusk.recovery_buff != 0;
	status->is_defence = referee_info.BuffMusk.defence_buff != 0;
	status->zone_status = 0; // 场地事件位到 zone_status 的映射尚未约定
	taskEXIT_CRITICAL();
	return 1;
}

/**
 * @brief  读取裁判数据,中断中读取保证速度
 * @param  buff: 读取到的裁判系统原始数据
 * @retval 是否对正误判断做处理
 * @attention  在此判断帧头和CRC校验,无误再写入数据，不重复判断帧头
 */
static void JudgeReadData(uint8_t *buff)
{
	uint16_t judge_length; // 统计一帧数据长度
	if (buff == NULL)	   // 空数据包，则不作任何处理
		return;

	// 写入帧头数据(5-byte),用于判断是否开始存储裁判数据
	memcpy(&referee_info.FrameHeader, buff, LEN_HEADER);

	// 判断帧头数据(0)是否为0xA5
	if (buff[SOF] == REFEREE_SOF)
	{
		// 帧头CRC8校验
		if (Verify_CRC8_Check_Sum(buff, LEN_HEADER) == TRUE)
		{
			// 统计一帧数据长度(byte),用于CR16校验
			judge_length = buff[DATA_LENGTH] + LEN_HEADER + LEN_CMDID + LEN_TAIL;
			// 帧尾CRC16校验
			if (Verify_CRC16_Check_Sum(buff, judge_length) == TRUE)
			{
				// 2个8位拼成16位int
				referee_info.CmdID = (buff[6] << 8 | buff[5]);
				if (referee_info.FrameHeader.DataLength != JudgeExpectedLength(referee_info.CmdID))
					return;
				// 解析数据命令码,将数据拷贝到相应结构体中(注意拷贝数据的长度)
				// 第8个字节开始才是数据 data=7
				switch (referee_info.CmdID)
				{
				case ID_game_state: // 0x0001
					memcpy(&referee_info.GameState, (buff + DATA_Offset), LEN_game_state);
					break;
				case ID_game_result: // 0x0002
					memcpy(&referee_info.GameResult, (buff + DATA_Offset), LEN_game_result);
					break;
				case ID_game_robot_survivors: // 0x0003
					memcpy(&referee_info.GameRobotHP, (buff + DATA_Offset), LEN_game_robot_HP);
					break;
				case ID_event_data: // 0x0101
					memcpy(&referee_info.EventData, (buff + DATA_Offset), LEN_event_data);
					break;
				case ID_supply_projectile_action: // 0x0102
					memcpy(&referee_info.SupplyProjectileAction, (buff + DATA_Offset), LEN_supply_projectile_action);
					break;
				case ID_game_robot_state: // 0x0201
					memcpy(&referee_info.GameRobotState, (buff + DATA_Offset), LEN_game_robot_state);
					referee_robot_state_valid = 1;
                    state_at=HAL_GetTick();seen_groups|=BP_REF_STATE;
					break;
				case ID_power_heat_data: // 0x0202
					memcpy(&referee_info.PowerHeatData, (buff + DATA_Offset), LEN_power_heat_data);
                    heat_at=HAL_GetTick();heat_sequence++;seen_groups|=BP_REF_HEAT;
					break;
				case ID_game_robot_pos: // 0x0203
					memcpy(&referee_info.GameRobotPos, (buff + DATA_Offset), LEN_game_robot_pos);
					break;
				case ID_buff_musk: // 0x0204
					memcpy(&referee_info.BuffMusk, (buff + DATA_Offset), LEN_buff_musk);
					break;
				case ID_aerial_robot_energy: // 0x0205
					memcpy(&referee_info.AerialRobotEnergy, (buff + DATA_Offset), LEN_aerial_robot_energy);
					break;
				case ID_robot_hurt: // 0x0206
					memcpy(&referee_info.RobotHurt, (buff + DATA_Offset), LEN_robot_hurt);
					break;
				case ID_shoot_data: // 0x0207
					memcpy(&referee_info.ShootData, (buff + DATA_Offset), LEN_shoot_data);
                    speed_at=HAL_GetTick();seen_groups|=BP_REF_SPEED;
					break;
				case ID_student_interactive: // 0x0301   syhtodo接收代码未测试
					memcpy(&referee_info.ReceiveData, (buff + DATA_Offset), LEN_receive_data);
					break;
				}
			}
		}
	}
}

/* DMA idle callbacks can contain partial or multiple referee frames. */
static void RefereeParseBuffered(void)
{
	while (referee_parse_len != 0)
	{
		if (referee_parse_buf[0] != REFEREE_SOF ||
			(referee_parse_len >= LEN_HEADER && !Verify_CRC8_Check_Sum(referee_parse_buf, LEN_HEADER)))
		{
			memmove(referee_parse_buf, referee_parse_buf + 1, --referee_parse_len);
			continue;
		}
		if (referee_parse_len < LEN_HEADER)
			return;

		uint16_t data_len = (uint16_t)referee_parse_buf[1] | ((uint16_t)referee_parse_buf[2] << 8);
		if (data_len > RE_RX_BUFFER_SIZE - LEN_HEADER - LEN_CMDID - LEN_TAIL)
		{
			memmove(referee_parse_buf, referee_parse_buf + 1, --referee_parse_len);
			continue;
		}
		uint16_t frame_len = data_len + LEN_HEADER + LEN_CMDID + LEN_TAIL;
		if (referee_parse_len < frame_len)
			return;

		if (Verify_CRC16_Check_Sum(referee_parse_buf, frame_len))
		{
			JudgeReadData(referee_parse_buf);
			DaemonReload(referee_daemon);
			referee_parse_len -= frame_len;
			memmove(referee_parse_buf, referee_parse_buf + frame_len, referee_parse_len);
		}
		else
			memmove(referee_parse_buf, referee_parse_buf + 1, --referee_parse_len);
	}
}

/*裁判系统串口接收回调函数,解析数据 */
static void RefereeRxCallback()
{
	for (uint16_t i = 0; i < referee_usart_instance->recv_len; ++i)
	{
		referee_parse_buf[referee_parse_len++] = referee_usart_instance->recv_buff[i];
		RefereeParseBuffered();
	}
}
// 裁判系统丢失回调函数,重新初始化裁判系统串口
static void RefereeLostCallback(void *arg)
{
	(void)arg;
	referee_robot_state_valid = 0;
    seen_groups=0;
	referee_parse_len = 0;
	memset(&referee_info.BuffMusk, 0, sizeof(referee_info.BuffMusk));
	USARTServiceInit(referee_usart_instance);
	LOGWARNING("[rm_ref] lost referee data");
}

/* 裁判系统通信初始化 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
    if(referee_usart_instance)return &referee_info; // CMD/Chassis/UI不得重复注册同一UART。
	USART_Init_Config_s conf;
	referee_robot_state_valid = 0;
    seen_groups=0;
	referee_parse_len = 0;
	conf.module_callback = RefereeRxCallback;
	conf.usart_handle = referee_usart_handle;
	conf.recv_buff_size = RE_RX_BUFFER_SIZE; // mx 255(u8)
	referee_usart_instance = USARTRegister(&conf);

	Daemon_Init_Config_s daemon_conf = {
		.callback = RefereeLostCallback,
		.owner_id = referee_usart_instance,
		.reload_count = 30, // 0.3s没有收到数据,则认为丢失,重启串口接收
	};
	referee_daemon = DaemonRegister(&daemon_conf);

	return &referee_info;
}

/**
 * @brief 裁判系统数据发送函数
 * @param
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
	USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
	osDelay(115);
}

void RefereeGetBoardStatus(RefereeBoardStatus *out)
{
    /* 三类命令有不同刷新周期。以下期限只属于本组，任何其他合法帧都不能续期。
     * 供电位在此仅复制到字段；是否控制输出由应用决定，本轮按用户要求不使用。 */
    uint32_t now=HAL_GetTick();float speed;
    taskENTER_CRITICAL();
    memset(out,0,sizeof(*out));
    if((seen_groups&BP_REF_STATE)&&now-state_at<1000u){
        out->valid|=BP_REF_STATE;out->robot_id=referee_info.GameRobotState.robot_id;
        out->heat_limit=referee_info.GameRobotState.shooter_barrel_heat_limit;
        out->cooling=referee_info.GameRobotState.shooter_barrel_cooling_value;
        out->chassis_power_limit_w=referee_info.GameRobotState.chassis_power_limit;
        if(referee_info.GameRobotState.power_management_chassis_output)out->output_flags|=BP_OUTPUT_CHASSIS;
        if(referee_info.GameRobotState.power_management_gimbal_output)out->output_flags|=BP_OUTPUT_GIMBAL;
        if(referee_info.GameRobotState.power_management_shooter_output)out->output_flags|=BP_OUTPUT_SHOOTER;
    }
    /* 第一17mm枪管的真实热量；heat_seq只在接收0x0202时递增。 */
    if((seen_groups&BP_REF_HEAT)&&now-heat_at<300u){
        out->valid|=BP_REF_HEAT;out->heat=referee_info.PowerHeatData.shooter_17mm_1_barrel_heat;
        out->heat_seq=heat_sequence;
    }
    speed=referee_info.ShootData.bullet_speed;
    /* 0x0207是实际射击事件，并非周期心跳。无新事件时不伪造新弹速样本。 */
    if((seen_groups&BP_REF_SPEED)&&now-speed_at<2000u&&referee_info.ShootData.shooter_id==1&&
       referee_info.ShootData.bullet_type==1&&isfinite(speed)&&speed>0&&speed<655.35f){
        out->valid|=BP_REF_SPEED;out->bullet_speed_cms=(uint16_t)(speed*100.0f);
    }
    taskEXIT_CRITICAL();
}
#endif
