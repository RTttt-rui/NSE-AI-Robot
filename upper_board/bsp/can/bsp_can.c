#include "bsp_can.h"
#include "bsp_dwt.h"
#include <string.h>
#include <math.h>
/* 注册期静态分配，运行期不申请堆；实例自然对齐，不作为线上内存布局。 */
static CANInstance instances[CAN_MX_REGISTER_CNT];
static uint8_t count,filters[2],initialized;
CANBusDiagnostics can_bus_diagnostics[2];
typedef struct {CANInstance *owner;uint32_t since;uint8_t active;} TxOwner;
static TxOwner owners[2][3];
static uint32_t retry_at[2];
static uint8_t recovering[2];
static CAN_HandleTypeDef *Bus(unsigned n){return n?&hcan2:&hcan1;}
static int BusIndex(CAN_HandleTypeDef *h){return h==&hcan1?0:(h==&hcan2?1:-1);}
static uint32_t Lock(void){uint32_t p=__get_PRIMASK();__disable_irq();return p;}
static void Unlock(uint32_t p){__set_PRIMASK(p);}
static int Start(unsigned b)
{
    CAN_HandleTypeDef *h=Bus(b);
    if(HAL_CAN_Start(h)!=HAL_OK)return 0;
    return HAL_CAN_ActivateNotification(h,CAN_IT_RX_FIFO0_MSG_PENDING|CAN_IT_RX_FIFO1_MSG_PENDING)==HAL_OK;
}
int CANBusReady(CAN_HandleTypeDef *h)
{
    int b=BusIndex(h);return b>=0 && !recovering[b] && h->State==HAL_CAN_STATE_LISTENING && !(h->Instance->ESR&CAN_ESR_BOFF);
}
CANInstance *CANRegister(CAN_Init_Config_s *cfg)
{
    if(!cfg || BusIndex(cfg->can_handle)<0 || cfg->rx_id>0x7ff || cfg->tx_id>0x7ff || count>=CAN_MX_REGISTER_CNT)return NULL;
    int b=BusIndex(cfg->can_handle);
    if(filters[b]>=14)return NULL;
    for(unsigned i=0;i<count;i++)if(instances[i].can_handle==cfg->can_handle && instances[i].rx_id==cfg->rx_id)return NULL;
    if(!initialized){initialized=1;for(unsigned i=0;i<2;i++)if(!Start(i)){recovering[i]=1;can_bus_diagnostics[i].init_errors++;}}
    if(!CANBusReady(cfg->can_handle))return NULL;
    CAN_FilterTypeDef f={0};
    f.FilterMode=CAN_FILTERMODE_IDLIST;f.FilterScale=CAN_FILTERSCALE_16BIT;
    f.FilterFIFOAssignment=(cfg->tx_id&1u)?CAN_RX_FIFO0:CAN_RX_FIFO1;
    f.SlaveStartFilterBank=14;f.FilterBank=(b?14u:0u)+filters[b];f.FilterActivation=CAN_FILTER_ENABLE;
    /* 四个16bit列表槽都填同一标准数据ID，不能让未初始化槽放进意外帧。 */
    f.FilterIdHigh=f.FilterIdLow=f.FilterMaskIdHigh=f.FilterMaskIdLow=cfg->rx_id<<5;
    if(HAL_CAN_ConfigFilter(cfg->can_handle,&f)!=HAL_OK){can_bus_diagnostics[b].init_errors++;return NULL;}
    CANInstance *p=&instances[count];memset(p,0,sizeof(*p));
    p->can_handle=cfg->can_handle;p->tx_id=cfg->tx_id;p->rx_id=cfg->rx_id;
    p->can_module_callback=cfg->can_module_callback;p->id=cfg->id;
    p->txconf.StdId=cfg->tx_id;p->txconf.IDE=CAN_ID_STD;p->txconf.RTR=CAN_RTR_DATA;p->txconf.DLC=8;
    uint32_t key=Lock();count++;filters[b]++;Unlock(key);return p;
}
CANTxResult CANTryTransmit(CANInstance *p)
{
    if(!p||BusIndex(p->can_handle)<0||p->txconf.DLC==0||p->txconf.DLC>8||p->txconf.IDE!=CAN_ID_STD||
       p->txconf.RTR!=CAN_RTR_DATA||p->txconf.StdId>0x7ff)return CAN_TX_INVALID;
    int b=BusIndex(p->can_handle);uint32_t key=Lock();
    if(!CANBusReady(p->can_handle)){Unlock(key);return CAN_TX_OFFLINE;}
    if(!HAL_CAN_GetTxMailboxesFreeLevel(p->can_handle)){
        can_bus_diagnostics[b].mailbox_full++;Unlock(key);return CAN_TX_FULL;
    }
    /* 查询空邮箱与提交必须原子；只保护寄存器提交，绝不在临界区等待。 */
    if(HAL_CAN_AddTxMessage(p->can_handle,&p->txconf,p->tx_buff,&p->tx_mailbox)!=HAL_OK){
        can_bus_diagnostics[b].tx_errors++;Unlock(key);return CAN_TX_ERROR;
    }
    for(unsigned i=0;i<3;i++)if(p->tx_mailbox==(1u<<i)){
        owners[b][i].owner=p;owners[b][i].since=HAL_GetTick();owners[b][i].active=1;
    }
    can_bus_diagnostics[b].tx_submitted++;Unlock(key);return CAN_TX_OK;
}
uint8_t CANTransmit(CANInstance *p,float timeout)
{
    if(!isfinite(timeout)||timeout<0)return 0;
    uint64_t start=DWT_GetTimeline_us();uint32_t budget=(uint32_t)(fminf(timeout,10.0f)*1000.0f);
    for(;;){
        CANTxResult r=CANTryTransmit(p);
        if(r==CAN_TX_OK)return 1;
        if(r!=CAN_TX_FULL || __get_IPSR() || DWT_GetTimeline_us()-start>=budget)return 0;
    }
}
void CANSetDLC(CANInstance *p,uint8_t n){if(p)p->txconf.DLC=(n>0&&n<=8)?n:0;}
void CANServiceTask(void)
{
    if(!initialized)return;
    uint32_t now=HAL_GetTick();
    for(unsigned b=0;b<2;b++){
        CAN_HandleTypeDef *h=Bus(b);
        /* 来源a61df64：原Bus-Off分支未加Lock()即修改recovering与owners[b]，与CANTryTransmit竞态；当前纳入关中断保护。 */
        uint32_t key=Lock();
        if(!recovering[b] && (h->Instance->ESR&CAN_ESR_BOFF)){
            recovering[b]=1;retry_at[b]=now;can_bus_diagnostics[b].generation++;can_bus_diagnostics[b].bus_offs++;
            (void)HAL_CAN_AbortTxRequest(h,CAN_TX_MAILBOX0|CAN_TX_MAILBOX1|CAN_TX_MAILBOX2);
            memset(owners[b],0,sizeof(owners[b]));
        }
        /* 无ACK未必Bus-Off：仅取消确实仍挂起且超20ms的归属邮箱，不误取消其他新帧。 */
        for(unsigned i=0;i<3;i++)if(owners[b][i].active){
            if(!HAL_CAN_IsTxMessagePending(h,1u<<i))owners[b][i].active=0;
            else if(now-owners[b][i].since>=20u){
                (void)HAL_CAN_AbortTxRequest(h,1u<<i);owners[b][i].active=0;
                can_bus_diagnostics[b].stale_aborts++;
            }
        }
        Unlock(key);
        if(recovering[b] && now-retry_at[b]>=100u){
            retry_at[b]=now;(void)HAL_CAN_Stop(h);
            if(Start(b) && !(h->Instance->ESR&CAN_ESR_BOFF)){
                recovering[b]=0;can_bus_diagnostics[b].recoveries++;
            }else{can_bus_diagnostics[b].recovery_errors++;(void)HAL_CAN_Init(h);}
        }
    }
}
static void Receive(CAN_HandleTypeDef *h,uint32_t fifo)
{
    int b=BusIndex(h);if(b<0)return;
    /* 最多16帧后退出；未清空的硬件FIFO会再次触发pending，避免一次ISR无限处理。 */
    unsigned handled=0;
    while(HAL_CAN_GetRxFifoFillLevel(h,fifo) && handled++<16u){
        CAN_RxHeaderTypeDef header={0};uint8_t data[8];
        if(HAL_CAN_GetRxMessage(h,fifo,&header,data)!=HAL_OK){can_bus_diagnostics[b].rx_errors++;break;}
        if(header.IDE!=CAN_ID_STD||header.RTR!=CAN_RTR_DATA||header.DLC>8){can_bus_diagnostics[b].rx_errors++;continue;}
        for(unsigned i=0;i<count;i++)if(instances[i].can_handle==h && instances[i].rx_id==header.StdId){
            CANInstance *p=&instances[i];p->rx_len=(uint8_t)header.DLC;
            memset(p->rx_buff,0,8);memcpy(p->rx_buff,data,header.DLC);
            if(p->can_module_callback)p->can_module_callback(p);
            break;
        }
    }
    if(HAL_CAN_GetRxFifoFillLevel(h,fifo))can_bus_diagnostics[b].rx_backlog++;
    uint32_t overrun=fifo==CAN_RX_FIFO0?CAN_RF0R_FOVR0:CAN_RF1R_FOVR1;
    if((fifo==CAN_RX_FIFO0?h->Instance->RF0R:h->Instance->RF1R)&overrun){
        can_bus_diagnostics[b].rx_overruns++;
        __HAL_CAN_CLEAR_FLAG(h,fifo==CAN_RX_FIFO0?CAN_FLAG_FOV0:CAN_FLAG_FOV1);
    }
}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h){Receive(h,CAN_RX_FIFO0);}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *h){Receive(h,CAN_RX_FIFO1);}

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#include "bsp_can.h"
#include "main.h"
#include "memory.h"
#include "stdlib.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

/* can instance ptrs storage, used for recv callback */
// 在CAN产生接收中断会遍历数组,选出hcan和rxid与发生中断的实例相同的那个,调用其回调函数
// @todo: 后续为每个CAN总线单独添加一个can_instance指针数组,提高回调查找的性能
static CANInstance *can_instance[CAN_MX_REGISTER_CNT] = {NULL};
static uint8_t idx; // 全局CAN实例索引,每次有新的模块注册会自增

/* ----------------two static function called by CANRegister()-------------------- */

/**
 * @brief 添加过滤器以实现对特定id的报文的接收,会被CANRegister()调用
 *        给CAN添加过滤器后,BxCAN会根据接收到的报文的id进行消息过滤,符合规则的id会被填入FIFO触发中断
 *
 * @note f407的bxCAN有28个过滤器,这里将其配置为前14个过滤器给CAN1使用,后14个被CAN2使用
 *       初始化时,奇数id的模块会被分配到FIFO0,偶数id的模块会被分配到FIFO1
 *       注册到CAN1的模块使用过滤器0-13,CAN2使用过滤器14-27
 *
 * @attention 你不需要完全理解这个函数的作用,因为它主要是用于初始化,在开发过程中不需要关心底层的实现
 *            享受开发的乐趣吧!如果你真的想知道这个函数在干什么,请联系作者或自己查阅资料(请直接查阅官方的reference manual)
 *
 * @param _instance can instance owned by specific module
 */
static void CANAddFilter(CANInstance *_instance)
{
    CAN_FilterTypeDef can_filter_conf;
    static uint8_t can1_filter_idx = 0, can2_filter_idx = 14; // 0-13给can1用,14-27给can2用

    can_filter_conf.FilterMode = CAN_FILTERMODE_IDLIST;                                                       // 使用id list模式,即只有将rxid添加到过滤器中才会接收到,其他报文会被过滤
    can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT;                                                      // 使用16位id模式,即只有低16位有效
    can_filter_conf.FilterFIFOAssignment = (_instance->tx_id & 1) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;              // 奇数id的模块会被分配到FIFO0,偶数id的模块会被分配到FIFO1
    can_filter_conf.SlaveStartFilterBank = 14;                                                                // 从第14个过滤器开始配置从机过滤器(在STM32的BxCAN控制器中CAN2是CAN1的从机)
    can_filter_conf.FilterIdLow = _instance->rx_id << 5;                                                      // 过滤器寄存器的低16位,因为使用STDID,所以只有低11位有效,高5位要填0
    can_filter_conf.FilterBank = _instance->can_handle == &hcan1 ? (can1_filter_idx++) : (can2_filter_idx++); // 根据can_handle判断是CAN1还是CAN2,然后自增
    can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;                                                     // 启用过滤器

    HAL_CAN_ConfigFilter(_instance->can_handle, &can_filter_conf);
}

/**
 * @brief 在第一个CAN实例初始化的时候会自动调用此函数,启动CAN服务
 *
 * @note 此函数会启动CAN1和CAN2,开启CAN1和CAN2的FIFO0 & FIFO1溢出通知
 *
 */
static void CANServiceInit()
{
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}

/* ----------------------- two extern callable function -----------------------*/

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    if (!idx)
    {
        CANServiceInit(); // 第一次注册,先进行硬件初始化
        LOGINFO("[bsp_can] CAN Service Init");
    }
    if (idx >= CAN_MX_REGISTER_CNT) // 超过最大实例数
    {
        while (1)
            LOGERROR("[bsp_can] CAN instance exceeded MAX num, consider balance the load of CAN bus");
    }
    for (size_t i = 0; i < idx; i++)
    { // 重复注册 | id重复
        if (can_instance[i]->rx_id == config->rx_id && can_instance[i]->can_handle == config->can_handle)
        {
            while (1)
                LOGERROR("[bsp_can] CAN%u rx [0x%03X] already registered, new tx [0x%03X], existing tx [0x%03X]",
                         (unsigned int)(config->can_handle == &hcan1 ? 1u : 2u),
                         (unsigned int)config->rx_id, (unsigned int)config->tx_id,
                         (unsigned int)can_instance[i]->tx_id);
        }
    }

    CANInstance *instance = (CANInstance *)malloc(sizeof(CANInstance)); // 分配空间
    memset(instance, 0, sizeof(CANInstance));                           // 分配的空间未必是0,所以要先清空
    // 进行发送报文的配置
    instance->txconf.StdId = config->tx_id; // 发送id
    instance->txconf.IDE = CAN_ID_STD;      // 使用标准id,扩展id则使用CAN_ID_EXT(目前没有需求)
    instance->txconf.RTR = CAN_RTR_DATA;    // 发送数据帧
    instance->txconf.DLC = 0x08;            // 默认发送长度为8
    // 设置回调函数和接收发送id
    instance->can_handle = config->can_handle;
    instance->tx_id = config->tx_id; // 好像没用,可以删掉
    instance->rx_id = config->rx_id;
    instance->can_module_callback = config->can_module_callback;
    instance->id = config->id;

    CANAddFilter(instance);         // 添加CAN过滤器规则
    can_instance[idx++] = instance; // 将实例保存到can_instance中

    return instance; // 返回can实例指针
}

/* @todo 目前似乎封装过度,应该添加一个指向tx_buff的指针,tx_buff不应该由CAN instance保存 */
/* 如果让CANinstance保存txbuff,会增加一次复制的开销 */
uint8_t CANTransmit(CANInstance *_instance, float timeout)
{
    static uint32_t busy_count;
    static volatile float wait_time __attribute__((unused)); // for cancel warning
    float dwt_start = DWT_GetTimeline_ms();
    while (HAL_CAN_GetTxMailboxesFreeLevel(_instance->can_handle) == 0) // 等待邮箱空闲
    {
        if (DWT_GetTimeline_ms() - dwt_start > timeout) // 超时
        {
            LOGWARNING("[bsp_can] CAN MAILbox full! failed to add msg to mailbox. Cnt [%d]", busy_count);
            busy_count++;
            return 0;
        }
    }
    wait_time = DWT_GetTimeline_ms() - dwt_start;
    // tx_mailbox会保存实际填入了这一帧消息的邮箱,但是知道是哪个邮箱发的似乎也没啥用
    if (HAL_CAN_AddTxMessage(_instance->can_handle, &_instance->txconf, _instance->tx_buff, &_instance->tx_mailbox))
    {
        LOGWARNING("[bsp_can] CAN bus BUS! cnt:%d", busy_count);
        busy_count++;
        return 0;
    }
    return 1; // 发送成功
}

void CANSetDLC(CANInstance *_instance, uint8_t length)
{
    // 发送长度错误!检查调用参数是否出错,或出现野指针/越界访问
    if (length > 8 || length == 0) // 安全检查
        while (1)
            LOGERROR("[bsp_can] CAN DLC error! check your code or wild pointer");
    _instance->txconf.DLC = length;
}

/* -----------------------belows are callback definitions--------------------------*/

/**
 * @brief 此函数会被下面两个函数调用,用于处理FIFO0和FIFO1溢出中断(说明收到了新的数据)
 *        所有的实例都会被遍历,找到can_handle和rx_id相等的实例时,调用该实例的回调函数
 *
 * @param _hcan
 * @param fifox passed to HAL_CAN_GetRxMessage() to get mesg from a specific fifo
 */
static void CANFIFOxCallback(CAN_HandleTypeDef *_hcan, uint32_t fifox)
{
    static CAN_RxHeaderTypeDef rxconf; // 同上
    uint8_t can_rx_buff[8];
    while (HAL_CAN_GetRxFifoFillLevel(_hcan, fifox)) // FIFO不为空,有可能在其他中断时有多帧数据进入
    {
        if (HAL_CAN_GetRxMessage(_hcan, fifox, &rxconf, can_rx_buff) != HAL_OK)
            break;
        if (rxconf.IDE != CAN_ID_STD || rxconf.RTR != CAN_RTR_DATA || rxconf.DLC > 8)
            continue; // 防止扩展帧/远程帧或非法DLC进入固定8字节缓冲。
        // // 从FIFO中获取数据
        for (size_t i = 0; i < idx; ++i)
        { // 两者相等说明这是要找的实例
            if (_hcan == can_instance[i]->can_handle && rxconf.StdId == can_instance[i]->rx_id)
            {
                if (can_instance[i]->can_module_callback != NULL) // 回调函数不为空就调用
                {
                    can_instance[i]->rx_len = rxconf.DLC;                      // 保存接收到的数据长度
                    memcpy(can_instance[i]->rx_buff, can_rx_buff, rxconf.DLC); // 消息拷贝到对应实例
                    can_instance[i]->can_module_callback(can_instance[i]);     // 触发回调进行数据解析和处理
                }
                break; // 仅结束实例查找，继续清空硬件FIFO，避免漏处理后续板间分片。
            }
        }
    }
}

/**
 * @brief 注意,STM32的两个CAN设备共享两个FIFO
 * 下面两个函数是HAL库中的回调函数,他们被HAL声明为__weak,这里对他们进行重载(重写)
 * 当FIFO0或FIFO1溢出时会调用这两个函数
 */
// 下面的函数会调用CANFIFOxCallback()来进一步处理来自特定CAN设备的消息

/**
 * @brief rx fifo callback. Once FIFO_0 is full,this func would be called
 *
 * @param hcan CAN handle indicate which device the oddest mesg in FIFO_0 comes from
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO0); // 调用我们自己写的函数来处理消息
}

/**
 * @brief rx fifo callback. Once FIFO_1 is full,this func would be called
 *
 * @param hcan CAN handle indicate which device the oddest mesg in FIFO_1 comes from
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO1); // 调用我们自己写的函数来处理消息
}

// 人工智能会毁灭人类吗？请在补全回答
#endif
