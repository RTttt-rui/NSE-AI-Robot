#ifndef NSE_BOARD_CONFIG_H
#define NSE_BOARD_CONFIG_H
/* 当前实机没有UI；两板统一关闭UI任务，裁判接收/功率/热量不受此开关影响。 */
#define NSE_UI_TASK_ENABLE 0
/* 人工默认只控制大Yaw；改成1前必须确认操作方式，上下板共同引用，避免同杆驱动两轴。 */
#define NSE_MANUAL_FOCUS_UPPER 0
/* 当前裁判0x0201结构没有可信的弹速上限字段。必须按实机规则/枪型人工配置，
 * 不能拿0x0207实测弹速冒充上限。0表示未知，不置上限有效位；按用户要求本轮暂不以此门控发射。 */
#define NSE_BULLET_SPEED_LIMIT_MPS 0u
/* 按用户要求恢复bb44372修改前的摩擦轮参考值30000；不以弹速/标定缺失阻断。
 * 这是驱动参考速度(deg/s)，不是m/s实测弹速，不能直接用作视觉弹速或规则上限。
 * 后续有转速—弹速标定表后，再启用CMD内暂存的弹速可信性检查。 */
/* 来源e338ae0旧值：#define NSE_FRICTION_SPEED_APS 8000.0f。
 * 停用原因：恢复降速前原值；当前生效定义见下方。 */
#define NSE_FRICTION_SPEED_APS 30000.0f
/* 当前协议固定17mm第一枪管，每发热预算10单位，另保留5单位裕量。
 * 改枪型/协议时需同时核对裁判字段、每发代价、机械分度及摩擦轮标定。 */
#define NSE_HEAT_PER_SHOT 10.0f
#define NSE_MAX_SHOOT_RATE 8.0f
/* 自瞄无目标扫描时是否允许下板大Yaw 360°旋转扫描：
 * 0（默认）= 大云台不进行扫描，仅上板小云台全行程(1520~3894) + Pitch 扫描；有目标仍执行±25°外柔和跟随。
 * 1        = 开启下板大Yaw 360°扫描(1圈/2s) + 上板小云台±20°协同扫描。
 * 修改后须同步重新编译并烧录上下板固件。 */
#ifndef NSE_BIG_YAW_VISION_SCAN_ENABLE
#define NSE_BIG_YAW_VISION_SCAN_ENABLE 0
#endif
#if NSE_BIG_YAW_VISION_SCAN_ENABLE != 0 && NSE_BIG_YAW_VISION_SCAN_ENABLE != 1
#error NSE_BIG_YAW_VISION_SCAN_ENABLE must be 0 or 1
#endif
#endif
