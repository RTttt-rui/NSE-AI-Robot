# Message Center 四大接口使用示例与链表遍历详解

## 一、四大接口使用示例

下面是一个完整的示例，模拟温度传感器发布温度数据，显示器订阅并显示温度：

```c
#include "message_center.h"
#include <stdio.h>

// 定义温度数据结构
typedef struct {
    float temperature;
    uint8_t sensor_id;
} TemperatureData_t;

int main() {
    // 1. 注册发布者：温度传感器
    Publisher_t *temp_sensor_pub = PubRegister("temperature_topic", sizeof(TemperatureData_t));
    
    // 2. 注册订阅者：显示器
    Subscriber_t *display_sub = SubRegister("temperature_topic", sizeof(TemperatureData_t));
    
    // 3. 模拟温度传感器发布数据
    TemperatureData_t temp_data = {25.5, 1}; // 25.5°C, 传感器ID=1
    PubPushMessage(temp_sensor_pub, &temp_data);
    
    // 4. 显示器获取并显示温度
    TemperatureData_t received_temp;
    if (SubGetMessage(display_sub, &received_temp)) {
        printf("当前温度: %.1f°C (传感器ID: %d)\n", 
               received_temp.temperature, received_temp.sensor_id);
    }
    
    return 0;
}
```

### 示例说明：

1. **PubRegister("temperature_topic", sizeof(TemperatureData_t))**
   - 注册一个名为"temperature_topic"的话题
   - 指定该话题的消息长度为`TemperatureData_t`结构体的大小
   - 返回一个发布者指针，用于后续发布消息

2. **SubRegister("temperature_topic", sizeof(TemperatureData_t))**
   - 订阅"temperature_topic"话题
   - 指定期望接收的数据长度
   - 返回一个订阅者指针，用于后续获取消息

3. **PubPushMessage(temp_sensor_pub, &temp_data)**
   - 通过发布者指针发布温度数据
   - 数据会被复制到所有订阅该话题的订阅者队列中

4. **SubGetMessage(display_sub, &received_temp)**
   - 通过订阅者指针获取最新消息
   - 返回1表示成功获取，0表示队列空

## 二、队列链表遍历通俗解释

### 1. 整体结构（就像班级通讯录）

想象一下，Message Center就像一个班级通讯录：

```
Message Center (班长) 
├── 话题1: "temperature_topic" (温度话题)
│   ├── 订阅者1: 显示器 (display_sub)
│   └── 订阅者2: 空调控制器 (ac_controller_sub)
├── 话题2: "humidity_topic" (湿度话题)
│   └── 订阅者1: 湿度显示器 (humidity_display_sub)
└── 话题3: "pressure_topic" (压力话题)
    └── 订阅者1: 压力报警器 (pressure_alarm_sub)
```

### 2. 链表遍历过程（就像查通讯录）

#### 发布消息时的遍历（PubPushMessage）：

当温度传感器发布消息时，Message Center会这样做：

```
步骤1: 找到"temperature_topic"话题
       ↓
步骤2: 从该话题的第一个订阅者开始
       ↓
步骤3: 给每个订阅者发送消息副本
       ↓
       订阅者1: 显示器 → 接收温度数据
       ↓
       订阅者2: 空调控制器 → 接收温度数据
       ↓
步骤4: 继续下一个订阅者，直到链表结束
```

**代码对应：**
```c
iter = pub->first_subs;  // 从第一个订阅者开始
while (iter) {          // 只要iter不为NULL，就继续
    // 给当前订阅者发送消息
    memcpy(iter->queue[iter->back_idx], data_ptr, pub->data_len);
    
    iter = iter->next_subs_queue;  // 移动到下一个订阅者
}
```

#### 获取消息时的遍历（SubGetMessage）：

当显示器获取消息时，它只访问自己的队列：

```
步骤1: 检查自己的消息队列是否为空
       ↓
步骤2: 如果不为空，从队列头部取出数据
       ↓
步骤3: 队列头指针后移，准备下次取数据
```

**代码对应：**
```c
if (sub->temp_size == 0) {
    return 0;  // 队列为空
}

// 从队列头部取出数据
memcpy(data_ptr, sub->queue[sub->front_idx], sub->data_len);

// 队列头指针后移（注意：这里有个bug！）
sub->front_idx = (sub->front_idx++) % QUEUE_SIZE;  // 应该是 sub->front_idx + 1
sub->temp_size--;
return 1;
```

### 3. 队列工作原理（就像快递柜）

每个订阅者都有自己的"快递柜"（队列）：

```
订阅者的队列（QUEUE_SIZE=1，所以只能存1个快递）：
┌─────────────┐
│ 快递柜位置0 │  ← front_idx=0, back_idx=0, temp_size=0（空）
└─────────────┘

当发布消息时：
1. 检查快递柜是否已满（temp_size == QUEUE_SIZE）
2. 如果满了，把最旧的快递推出去（front_idx++）
3. 把新快递放进快递柜（back_idx位置）
4. back_idx后移，temp_size增加

当获取消息时：
1. 检查是否有快递（temp_size > 0）
2. 从front_idx位置取出快递
3. front_idx后移，temp_size减少
```

### 4. 链表 vs 数组（通讯录 vs 名片夹）

- **链表**：像班级通讯录，可以动态添加/删除成员，不需要预先知道数量
- **数组**：像固定大小的名片夹，访问快但扩展性差

Message Center使用链表是因为：
- 话题数量和订阅者数量不确定
- 可以动态添加新话题和新订阅者
- 遍历虽然慢，但嵌入式系统中话题通常很少

## 三、关键点总结

1. **发布者链表**：Message Center管理所有话题，像班级通讯录
2. **订阅者链表**：每个话题管理自己的订阅者，像该话题的粉丝群
3. **队列**：每个订阅者有自己的消息缓存，像个人快递柜
4. **遍历**：发布时遍历所有订阅者，获取时只访问自己的队列

这种设计实现了模块间的解耦，就像：
- 温度传感器只管发布温度，不管谁在接收
- 显示器只管获取温度，不管谁在发布
- Message Center负责中间的传递工作

这就是发布-订阅模式的核心思想！