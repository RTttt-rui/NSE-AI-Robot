# 	Message Center 四大接口详解与 FreeRTOS 队列对比

## 整体架构

Message Center 是一个**伪 PubSub（发布-订阅）**机制，核心数据结构为：

- **Publisher_t 链表**：所有话题（topic）通过链表串联，每个话题节点挂载一个 Subscriber_t 链表
- **Subscriber_t**：内部用循环数组模拟 FIFO 队列（`QUEUE_SIZE=1`，只保留最新一条消息）
- **哑节点**：`message_center` 作为链表头，简化插入逻辑，不需要特殊处理首节点

结构示意：

```
message_center (哑节点)
    └──next_topic_node──► Publisher_t("chassis") ──next_topic_node──► Publisher_t("gimbal") ──► NULL
                              |first_subs                                    |first_subs
                              ▼                                              ▼
                         Subscriber_t ──next_subs──► Subscriber_t ──► NULL   Subscriber_t ──► NULL
                         [queue[0]]             [queue[0]]                  [queue[0]]
```

---

## Fake Head Node（哑节点/哨兵节点）详解

### 什么是 Fake Head Node

Fake Head Node（也叫哑节点、哨兵节点、dummy node）是链表操作中的一种经典编程技巧：**在链表头部额外添加一个不存储有效数据的节点**，使得所有对链表的插入、删除操作都可以统一处理，无需对"链表为空"或"操作发生在头部"做特殊判断。

### 为什么需要它

以单链表的尾部插入为例，**没有哑节点**时需要处理两种情况：

```c
// 没有哑节点：必须特殊处理链表为空的情况
void Append(Node **head, Node *new_node)
{
    if (*head == NULL)        // 特殊情况：链表为空
    {
        *head = new_node;     // 需要修改 head 指针本身
        return;
    }
    Node *iter = *head;       // 一般情况：遍历到尾部
    while (iter->next)
        iter = iter->next;
    iter->next = new_node;
}
```

**有了哑节点**后，链表永远不为空（至少有哑节点存在），逻辑统一：

```c
// 有哑节点：不需要特殊处理
void Append(Node *dummy, Node *new_node)
{
    Node *iter = dummy;           // 从哑节点开始遍历
    while (iter->next)
        iter = iter->next;
    iter->next = new_node;        // 统一逻辑，无需判断空链表
}
```

### Message Center 中的具体应用

在 `message_center.c` 中，哑节点的定义：

```c
static Publisher_t message_center = {
    .topic_name = "Message_Manager",   // 这个名字不会被使用，只是占位
    .first_subs = NULL,                 // 哑节点没有订阅者
    .next_topic_node = NULL             // 初始时链表为空
};
```

它在 `PubRegister` 中的作用：

```c
Publisher_t *PubRegister(char *name, uint8_t data_len)
{
    Publisher_t *node = &message_center;    // 从哑节点开始
    while (node->next_topic_node)           // 直接遍历，不需要判断链表是否为空
    {
        node = node->next_topic_node;
        // ... 查找逻辑
    }
    // 在尾部插入新节点，无论链表之前有没有数据，逻辑完全一样
    node->next_topic_node = malloc(sizeof(Publisher_t));
    // ...
}
```

**如果没有哑节点**，`PubRegister` 就必须这样写：

```c
Publisher_t *PubRegister(char *name, uint8_t data_len)
{
    // 特殊情况：第一个话题节点
    if (topic_list_head == NULL)
    {
        topic_list_head = malloc(sizeof(Publisher_t));
        // ... 初始化
        return topic_list_head;
    }
    // 一般情况：遍历查找
    Publisher_t *node = topic_list_head;
    while (node->next_topic_node)
    // ...
}
```

### 对比总结

| | 无哑节点 | 有哑节点 |
|---|---|---|
| **空链表判断** | 必须单独处理 `head == NULL` | 永远不需要，哑节点始终存在 |
| **头部插入** | 需要修改 head 指针 | 统一为 `dummy->next = new_node` |
| **代码复杂度** | 每个操作都有 if/else 分支 | 逻辑统一，无分支 |
| **额外开销** | 无 | 多占一个节点的内存（可忽略） |

核心思想：**用一小段固定内存换取代码的简化和逻辑的统一**，这是嵌入式和系统编程中非常常见的技巧。

---

## 从零理解：四大函数入门解析

> 本节面向 C 语言基础薄弱、不了解数据结构的读者，用生活类比 + 逐行注释的方式讲解。

### 先理解整体：消息中心是什么

想象一个**杂志订阅系统**：

- **话题（topic）** = 一本杂志的名称，比如"底盘数据"、"云台数据"
- **发布者（Publisher）** = 杂志社，负责往杂志上写内容
- **订阅者（Subscriber）** = 读者，每人有一个小信箱，杂志社会把杂志投递到每个读者的信箱里

关键规则：
1. 一个杂志社写内容，**所有**订了这本杂志的读者都会收到一份
2. 每个读者的信箱容量有限（当前只有1格），新杂志到了会覆盖旧的
3. 读者随时可以查看信箱，有新杂志就取走，没有就返回"空"

用代码表示就是：

```
杂志管理中心（哑节点，不存真数据）
  └─ 杂志社A（话题:"底盘数据"）
  │    ├─ 读者1的信箱
  │    └─ 读者2的信箱
  └─ 杂志社B（话题:"云台数据"）
       └─ 读者3的信箱
```

---

### 两个结构体：Publisher_t 和 Subscriber_t

在理解函数之前，先看这两个"模板"长什么样。

#### Publisher_t — 发布者（杂志社）

```c
typedef struct ent
{
    char topic_name[MAX_TOPIC_NAME_LEN + 1];  // 话题名，比如"底盘数据"，最多32个字符
    uint8_t data_len;                          // 这本杂志每期有多少页（消息的字节长度）
    Subscriber_t *first_subs;                  // 指向第一个读者的指针，通过它可以找到所有读者
    struct ent *next_topic_node;               // 指向下一个杂志社的指针，所有杂志社串成一条链
    uint8_t pub_registered_flag;               // 标记：这个杂志社是否已经开业
} Publisher_t;
```

用图理解：

```
Publisher_t（"底盘数据"杂志社）
├── topic_name = "底盘数据"
├── data_len = 12          （每条消息12字节）
├── first_subs ──────────────► Subscriber_t（读者1）
├── next_topic_node ─────────► Publisher_t（"云台数据"杂志社）
└── pub_registered_flag = 1 （已开业）
```

#### Subscriber_t — 订阅者（读者+信箱）

```c
typedef struct mqt
{
    void *queue[QUEUE_SIZE];  // 信箱！每个格子是一个指针，指向存放消息的内存
    uint8_t data_len;         // 每条消息的长度（和杂志社的页数一致）
    uint8_t front_idx;        // 读到哪里了（队头索引）
    uint8_t back_idx;         // 最新一期放在哪（队尾索引）
    uint8_t temp_size;        // 信箱里有几条未读消息
    struct mqt *next_subs_queue;  // 指向下一个读者的指针，同话题的读者串成一条链
} Subscriber_t;
```

用图理解（QUEUE_SIZE=1 时）：

```
Subscriber_t（读者1的信箱）
├── queue[0] ──► [12字节的内存]  ←── 这里面存着最新收到的消息
├── data_len = 12
├── front_idx = 0
├── back_idx = 0
├── temp_size = 1    （有1条未读消息）
└── next_subs_queue ──► Subscriber_t（读者2的信箱）
```

---

### 前置知识：代码中出现的 C 语言要点

| 语法 | 含义 | 在本代码中的作用 |
|------|------|----------------|
| `malloc(size)` | 向系统申请 size 字节的内存，返回起始地址 | 动态创建新节点 |
| `memset(ptr, 0, size)` | 把 ptr 开始的 size 个字节全部清零 | 新申请的内存可能有垃圾值，清零确保干净 |
| `memcpy(dst, src, size)` | 把 src 开始的 size 个字节复制到 dst | 拷贝消息数据 |
| `strcmp(a, b) == 0` | 比较两个字符串是否相同 | 判断话题名是否已存在 |
| `strnlen(s, max)` | 获取字符串长度，最多查 max 个字符 | 检查话题名是否超长 |
| `指针->成员` | 通过指针访问结构体的成员 | 如 `node->next_topic_node` |
| `while(ptr)` | 当指针不为 NULL 时继续循环 | 遍历链表，遇到 NULL 停下 |

---

### 函数1：PubRegister — 注册成为发布者（开杂志社）

**一句话理解：** 如果这个话题的杂志社已经存在，直接加入；如果不存在，新建一个杂志社。

```c
    Publisher_t *PubRegister(char *name, uint8_t data_len)
    {
        // 第一步：检查话题名是否太长（超过32个字符就报错卡死）
        CheckName(name);

        // 第二步：从"杂志管理中心"（哑节点）开始，沿着链表一个一个找
        Publisher_t *node = &message_center;  // node 是"当前正在看的那个节点"

        while (node->next_topic_node)  // 只要后面还有杂志社，就继续找
        {
            node = node->next_topic_node;  // 跳到下一个杂志社

            if (strcmp(node->topic_name, name) == 0)  // 名字一样！说明这个话题已经有人建了
            {
                CheckLen(data_len, node->data_len);  // 确认消息长度一致（不同就报错）
                node->pub_registered_flag = 1;       // 标记为"已注册"
                return node;                          // 直接返回这个已有的杂志社
            }
        }

        // 第三步：走完整个链表都没找到同名话题，说明是新话题，要创建新杂志社
        node->next_topic_node = (Publisher_t *)malloc(sizeof(Publisher_t));  // 申请新内存
        memset(node->next_topic_node, 0, sizeof(Publisher_t));               // 清零
        node->next_topic_node->data_len = data_len;        // 设置消息长度
        strcpy(node->next_topic_node->topic_name, name);   // 设置话题名
        node->pub_registered_flag = 1;                      // 标记已注册
        return node->next_topic_node;                       // 返回新创建的杂志社
    }
```

**执行过程图解：**

场景：先注册"底盘数据"，再注册"云台数据"，再注册"底盘数据"

```
初始状态：
  message_center ──► NULL

PubRegister("底盘数据", 12)：
  遍历：没有下一个节点 → 创建新节点
  message_center ──► Publisher("底盘数据") ──► NULL
  返回：Publisher("底盘数据") 的指针

PubRegister("云台数据", 8)：
  遍历：找到"底盘数据"→ 名字不匹配 → 下一个是NULL → 创建新节点
  message_center ──► Publisher("底盘数据") ──► Publisher("云台数据") ──► NULL
  返回：Publisher("云台数据") 的指针

PubRegister("底盘数据", 12)：
  遍历：找到"底盘数据"→ 名字匹配！→ 直接返回已有节点
  返回：Publisher("底盘数据") 的指针（和第一次一样）
```

---

### 函数2：SubRegister — 注册成为订阅者（订杂志）

**一句话理解：** 先确保这个话题的杂志社存在，然后创建一个读者的信箱，挂到杂志社的读者链表末尾。

```c
Subscriber_t *SubRegister(char *name, uint8_t data_len)
{
    // 第一步：调用 PubRegister 确保话题存在
    //   - 如果话题已存在：返回已有的 Publisher 节点
    //   - 如果话题不存在：自动创建一个新的 Publisher 节点
    //   这就是为什么"订阅者可以先于发布者注册"
    Publisher_t *pub = PubRegister(name, data_len);

    // 第二步：创建新的读者（订阅者）节点
    Subscriber_t *ret = (Subscriber_t *)malloc(sizeof(Subscriber_t));  // 申请内存
    memset(ret, 0, sizeof(Subscriber_t));  // 清零！新内存里可能有垃圾值

    // 第三步：设置消息长度
    ret->data_len = data_len;

    // 第四步：为信箱的每个格子分配存消息的内存
    // queue[i] 里存的是指针，不是数据本身
    // 需要额外 malloc 一块 data_len 大小的空间来真正存放消息
    for (size_t i = 0; i < QUEUE_SIZE; ++i)
    {
        ret->queue[i] = malloc(data_len);  // queue[0] 指向一块 data_len 字节的内存
    }

    // 第五步：把新读者挂到杂志社的读者链表上
    if (pub->first_subs == NULL)   // 还没有任何读者
    {
        pub->first_subs = ret;     // 新读者就是第一个读者
        return ret;
    }

    // 已经有读者了，遍历到链表末尾，把新读者接上去
    Subscriber_t *sub = pub->first_subs;  // sub 是遍历用的临时指针
    while (sub->next_subs_queue)          // 只要后面还有读者，继续走
    {
        sub = sub->next_subs_queue;       // 走到下一个读者
    }
    sub->next_subs_queue = ret;           // 把新读者接到末尾
    return ret;
}
```

**执行过程图解：**

场景：两个人订阅"底盘数据"

```
初始：PubRegister("底盘数据") 后：
  Publisher("底盘数据")
    └── first_subs ──► NULL   （还没有读者）

SubRegister("底盘数据", 12) 第一次：
  Publisher("底盘数据")
    └── first_subs ──► Subscriber_1 ──► NULL
                        [queue[0]→12字节内存]

SubRegister("底盘数据", 12) 第二次：
  Publisher("底盘数据")
    └── first_subs ──► Subscriber_1 ──► Subscriber_2 ──► NULL
                        [queue[0]]       [queue[0]]
```

---

### 函数3：SubGetMessage — 订阅者获取消息（查看信箱）

**一句话理解：** 打开信箱，如果有未读消息就取走一份拷贝，返回1；如果信箱空就返回0。

```c
uint8_t SubGetMessage(Subscriber_t *sub, void *data_ptr)
{
    // 第一步：信箱是空的吗？
    if (sub->temp_size == 0)  // temp_size 记录着未读消息数量
    {
        return 0;  // 没有新消息，返回0告诉调用者"没有数据"
    }

    // 第二步：把队头（最早的未读消息）拷贝到调用者提供的地址
    // sub->queue[sub->front_idx] 是消息存放的地址
    // data_ptr 是调用者想要存放数据的地址
    // sub->data_len 是要拷贝多少字节
    memcpy(data_ptr, sub->queue[sub->front_idx], sub->data_len);

    // 第三步：移动队头索引，表示这条消息已经读过了
    // ⚠ 这里有个 bug：应该是 (sub->front_idx + 1)，不是 (sub->front_idx++)
    sub->front_idx = (sub->front_idx++) % QUEUE_SIZE;

    // 第四步：未读消息数量减1
    sub->temp_size--;

    return 1;  // 成功获取消息，返回1
}
```

**用信箱类比理解每个变量：**

```
信箱（QUEUE_SIZE=1 时）：

  queue[0] ──► [消息数据]
  front_idx = 0     ←── 读的位置（从这取消息）
  back_idx  = 0     ←── 写的位置（往这放消息）
  temp_size = 1     ←── 有1条未读

取消息后：

  queue[0] ──► [消息数据]   ← 数据还在内存里，但 front_idx 移动了，视为已读
  front_idx = 0             ← 因为 QUEUE_SIZE=1，(0+1)%1=0，又回到0
  back_idx  = 0
  temp_size = 0             ← 未读数量变为0，下次再调 SubGetMessage 就返回0了
```

**调用方式：**

```c
ChassisData recv;
if (SubGetMessage(my_sub, &recv))   // 有新消息
{
    // 使用 recv.a, recv.b 等数据
}
else                                 // 没有新消息
{
    // 用上一次的数据，或者什么都不做
}
```

---

### 函数4：PubPushMessage — 发布者推送消息（杂志社发刊）

**一句话理解：** 杂志社出新刊了，把新内容投递到每个读者的信箱里。如果信箱满了，就扔掉最旧的那期，放入最新的。

```c
uint8_t PubPushMessage(Publisher_t *pub, void *data_ptr)
{
    static Subscriber_t *iter;   // 遍历用的临时指针（static 在这里没有实际意义，可以改成局部变量）
    iter = pub->first_subs;      // 从这本杂志的第一个读者开始

    while (iter)                 // 只要还有读者，就继续投递
    {
        // 信箱满了吗？
        if (iter->temp_size == QUEUE_SIZE)  // 队列已满
        {
            // 扔掉最旧的消息：front_idx 前移一格
            // 相当于"假装读掉了最旧的那期"
            iter->front_idx = (iter->front_idx + 1) % QUEUE_SIZE;
            iter->temp_size--;   // 未读数量减1（扔掉了1条）
        }

        // 把新消息拷贝到信箱的 back_idx 位置
        memcpy(iter->queue[iter->back_idx], data_ptr, pub->data_len);

        // back_idx 后移一格，指向下一个可写入的位置
        iter->back_idx = (iter->back_idx + 1) % QUEUE_SIZE;

        // 未读数量加1
        iter->temp_size++;

        // 移动到下一个读者
        iter = iter->next_subs_queue;
    }

    return 1;  // 返回1（TODO: 应该返回成功投递的读者数量）
}
```

**执行过程图解（QUEUE_SIZE=1，3个订阅者）：**

```
推送前：
  Subscriber_1: temp_size=1, queue[0]="旧数据A"   ← 信箱满
  Subscriber_2: temp_size=1, queue[0]="旧数据B"   ← 信箱满
  Subscriber_3: temp_size=0, queue[0]=空           ← 信箱空

PubPushMessage(pub, "新数据") 执行：

  处理 Subscriber_1：
    temp_size(1) == QUEUE_SIZE(1) → 满了！
      front_idx前移（丢弃旧数据A），temp_size=0
    写入"新数据"到 queue[0]
    back_idx后移，temp_size=1
  结果：queue[0]="新数据", temp_size=1

  处理 Subscriber_2：
    同上，旧数据B被覆盖
  结果：queue[0]="新数据", temp_size=1

  处理 Subscriber_3：
    temp_size(0) != QUEUE_SIZE(1) → 没满，直接写
    写入"新数据"到 queue[0]
    back_idx后移，temp_size=1
  结果：queue[0]="新数据", temp_size=1

推送后：
  三个订阅者都收到了"新数据"，各自的 queue 独立
```

---

### 四个函数协作的完整流程

用一个完整例子串起来：

```c
// ===== 初始化阶段 =====

// 1. 模块A：注册为"底盘数据"的发布者
Publisher_t *chassis_pub = PubRegister("底盘数据", sizeof(ChassisData));
//   内部：创建 Publisher("底盘数据") 节点，挂到链表上

// 2. 模块B：订阅"底盘数据"
Subscriber_t *ctrl_sub = SubRegister("底盘数据", sizeof(ChassisData));
//   内部：PubRegister 找到已有话题 → 创建 Subscriber 节点 → 挂到 Publisher 的读者链表

// 3. 模块C：也订阅"底盘数据"
Subscriber_t *ui_sub = SubRegister("底盘数据", sizeof(ChassisData));
//   内部：同上，创建另一个 Subscriber 节点

// 此时结构：
// Publisher("底盘数据")
//   ├── first_subs ──► ctrl_sub ──► ui_sub ──► NULL

// ===== 运行阶段 =====

// 4. 模块A：发布底盘数据
ChassisData data = {.speed = 1.5, .angle = 30};
PubPushMessage(chassis_pub, &data);
//   内部：遍历 ctrl_sub 和 ui_sub，把 data 拷贝到各自的 queue[0]

// 5. 模块B：获取底盘数据
ChassisData recv;
if (SubGetMessage(ctrl_sub, &recv))
{
    // recv.speed == 1.5, recv.angle == 30
    // 使用数据控制底盘
}

// 6. 模块C：获取底盘数据
ChassisData recv2;
if (SubGetMessage(ui_sub, &recv2))
{
    // recv2.speed == 1.5, recv2.angle == 30
    // 使用数据更新UI显示
}
```

关键点：**模块A不需要知道模块B和C的存在**，模块B和C也不需要知道模块A的存在。它们只和"话题名"打交道，实现了完全解耦。

---

## 四大接口详解

### 1. PubRegister — 发布者注册

**函数签名：**

```c
Publisher_t *PubRegister(char *name, uint8_t data_len);
```

**作用：** 在消息中心注册一个话题，成为该话题的发布者。

**代码流程（message_center.c:32-53）：**

```
1. CheckName(name)           → 检查话题名长度是否超过32字节
2. 从哑节点开始遍历 Publisher 链表
   ├─ 找到同名话题 → CheckLen 校验数据长度一致 → 置 pub_registered_flag=1 → 返回已有节点
   └─ 遍历完未找到 → 在链表尾部 malloc 新 Publisher_t → memset清零 → 设置topic_name和data_len → 返回新节点
```

**逐行解析：**

```c
Publisher_t *PubRegister(char *name, uint8_t data_len)
{
    CheckName(name);                                    // 检查话题名长度 ≤ 32
    Publisher_t *node = &message_center;                // 从哑节点开始遍历
    while (node->next_topic_node)                       // 遍历所有已注册的话题
    {
        node = node->next_topic_node;                   // 移动到下一个话题节点
        if (strcmp(node->topic_name, name) == 0)        // 发现同名话题
        {
            CheckLen(data_len, node->data_len);         // 校验数据长度一致
            node->pub_registered_flag = 1;              // 标记发布者已注册
            return node;                                // 返回已有节点（复用）
        }
    }
    // 遍历完未找到，在链表尾部创建新话题
    node->next_topic_node = (Publisher_t *)malloc(sizeof(Publisher_t));
    memset(node->next_topic_node, 0, sizeof(Publisher_t));
    node->next_topic_node->data_len = data_len;
    strcpy(node->next_topic_node->topic_name, name);
    node->next_topic_node->pub_registered_flag = 1;
    return node->next_topic_node;
}
```

**关键设计点：**

- 同一话题可以被多次 `PubRegister`，返回同一个 `Publisher_t*`（共享发布权）
- 如果先 `SubRegister` 再 `PubRegister`，由于 `SubRegister` 内部调用了 `PubRegister`，话题节点已存在，直接复用
- 哑节点技巧（dumb head）：`message_center` 自身不存储有效数据，只作为遍历起点，避免对链表头做特殊处理

---

### 2. SubRegister — 订阅者注册

**函数签名：**

```c
Subscriber_t *SubRegister(char *name, uint8_t data_len);
```

**作用：** 订阅指定话题，返回一个独立的订阅者实例。

**代码流程（message_center.c:55-81）：**

```
1. PubRegister(name, data_len)   → 查找或创建话题节点（保证话题一定存在）
2. malloc 新 Subscriber_t        → memset清零
3. 为队列中每个槽位 malloc(data_len) 的缓冲区
4. 挂载到该话题的订阅者链表尾部
   ├─ first_subs == NULL → 直接作为首节点
   └─ 遍历链表到尾部 → sub->next_subs_queue = 新节点
5. 返回新 Subscriber_t*
```

**逐行解析：**

```c
Subscriber_t *SubRegister(char *name, uint8_t data_len)
{
    Publisher_t *pub = PubRegister(name, data_len);     // 确保话题节点存在
    // 创建新的订阅者节点
    Subscriber_t *ret = (Subscriber_t *)malloc(sizeof(Subscriber_t));
    memset(ret, 0, sizeof(Subscriber_t));
    ret->data_len = data_len;
    // 为队列的每个元素分配独立的数据缓冲区
    for (size_t i = 0; i < QUEUE_SIZE; ++i)
    {
        ret->queue[i] = malloc(data_len);               // queue[]存的是void*指针
    }
    // 挂载到订阅者链表尾部
    if (pub->first_subs == NULL)
    {
        pub->first_subs = ret;                          // 第一个订阅者，直接挂载
        return ret;
    }
    Subscriber_t *sub = pub->first_subs;                // 遍历到链表尾部
    while (sub->next_subs_queue)
    {
        sub = sub->next_subs_queue;
    }
    sub->next_subs_queue = ret;                         // 尾部插入新订阅者
    return ret;
}
```

**关键设计点：**

- 每个订阅者有**独立的队列缓冲区**（`queue[i] = malloc(data_len)`），互不干扰
- `queue` 数组存的是 `void*` 指针，指向动态分配的数据缓冲区，因此兼容任意数据类型
- 订阅者可以**先于发布者**注册（`PubRegister` 内部会自动创建话题节点）
- 每次订阅都会创建新的 Subscriber_t 实例，即使订阅同一个话题，各订阅者也各自独立

---

### 3. SubGetMessage — 订阅者获取消息

**函数签名：**

```c
uint8_t SubGetMessage(Subscriber_t *sub, void *data_ptr);
```

**作用：** 从订阅者队列中取出最早的一条消息（FIFO 出队）。

**返回值：** 0 = 队列空，无新消息；1 = 成功获取消息

**代码流程（message_center.c:84-94）：**

```
1. temp_size == 0 → 队列空，返回0
2. memcpy(data_ptr, queue[front_idx], data_len)  → 将队头数据拷贝到用户缓冲区
3. front_idx 后移一位（循环）
4. temp_size--                                    → 队列长度减1
5. 返回1（成功获取）
```

**逐行解析：**

```c
uint8_t SubGetMessage(Subscriber_t *sub, void *data_ptr)
{
    if (sub->temp_size == 0)                           // 队列为空
    {
        return 0;                                      // 无新消息
    }
    memcpy(data_ptr, sub->queue[sub->front_idx], sub->data_len);  // 拷贝队头数据
    sub->front_idx = (sub->front_idx++) % QUEUE_SIZE;  // ⚠ 此处有 bug（见下文）
    sub->temp_size--;                                  // 队列长度-1
    return 1;                                          // 成功获取
}
```

> **Bug 说明（第91行）：**
>
> ```c
> sub->front_idx = (sub->front_idx++) % QUEUE_SIZE;
> ```
>
> 这是**未定义行为**——同时在赋值和 `++` 中修改 `front_idx`。正确写法应为：
>
> ```c
> sub->front_idx = (sub->front_idx + 1) % QUEUE_SIZE;
> ```
>
> 由于当前 `QUEUE_SIZE=1`，取模结果始终为 0，bug 被掩盖，不会造成实际问题。但如果将来 `QUEUE_SIZE` 改为大于 1 的值，将会导致索引错误。

---

### 4. PubPushMessage — 发布者推送消息

**函数签名：**

```c
uint8_t PubPushMessage(Publisher_t *pub, void *data_ptr);
```

**作用：** 向所有订阅了该话题的订阅者推送新消息。

**返回值：** 当前固定返回1（TODO: 应返回成功推送的订阅者数量）

**代码流程（message_center.c:96-117）：**

```
1. iter = pub->first_subs   → 从第一个订阅者开始
2. 遍历订阅者链表，对每个订阅者：
   ├─ 队列满 (temp_size == QUEUE_SIZE)?
   │   ├─ 是 → front_idx前移（丢弃最老数据）→ temp_size--
   │   └─ 否 → 跳过
   ├─ memcpy(queue[back_idx], data_ptr, data_len)  → 写入新数据到队尾
   ├─ back_idx = (back_idx + 1) % QUEUE_SIZE       → 队尾后移
   ├─ temp_size++                                   → 队列长度+1
   └─ iter = iter->next_subs_queue                  → 下一个订阅者
3. 返回1
```

**逐行解析：**

```c
uint8_t PubPushMessage(Publisher_t *pub, void *data_ptr)
{
    static Subscriber_t *iter;
    iter = pub->first_subs;                            // 从第一个订阅者开始
    while (iter)                                       // 遍历所有订阅者
    {
        if (iter->temp_size == QUEUE_SIZE)             // 队列已满
        {
            // 丢弃最老的数据：front前移，相当于出队
            iter->front_idx = (iter->front_idx + 1) % QUEUE_SIZE;
            iter->temp_size--;
        }
        // 将新数据写入队尾
        memcpy(iter->queue[iter->back_idx], data_ptr, pub->data_len);
        iter->back_idx = (iter->back_idx + 1) % QUEUE_SIZE;
        iter->temp_size++;                             // 入队，长度+1

        iter = iter->next_subs_queue;                  // 访问下一个订阅者
    }
    return 1;
}
```

**关键设计点：**

- 队列满时**覆盖最老数据**而非阻塞等待，保证订阅者始终能拿到最新消息
- 这是一种**非阻塞、覆盖式**的策略（Latest-Wins），适合实时系统中"只关心最新状态"的场景
- 每个订阅者独立接收数据副本，互不影响
- `iter` 声明为 `static`，但此处无实际意义（每次进入函数都会重新赋值），可改为局部变量

---

## 与 FreeRTOS 队列的对比

### 对比总览

| 维度 | Message Center | FreeRTOS Queue |
|------|---------------|----------------|
| **通信模型** | 发布-订阅（PubSub），一对多广播 | 点对点，一对一收发 |
| **耦合关系** | 松耦合：发布者不知道订阅者是谁 | 紧耦合：收发双方必须持有同一个 Queue Handle |
| **数据流向** | 一个 Publisher → 多个 Subscriber | 一个 Queue → 一个接收任务（多发送单接收最常见） |
| **队列满策略** | **覆盖最老数据**（Latest-Wins），永不阻塞 | 可选：阻塞等待 / 覆盖队头 (`xQueueOverwrite`) / 直接丢弃 |
| **队列长度** | 固定 `QUEUE_SIZE=1`（宏定义，所有话题统一） | 每个 Queue 独立指定长度（如 `xQueueCreate(5, sizeof(Msg))`） |
| **阻塞机制** | **无**，纯轮询，SubGetMessage 立即返回 | 支持**阻塞等待**，任务可挂起直到有数据/有空间 |
| **线程安全** | **无保护**，多任务并发 push/get 会竞争 | 内置**互斥保护**，ISR 安全（`FromISR` 变体） |
| **内存管理** | `malloc` 动态分配，嵌入式有碎片风险 | 创建时静态分配（`xQueueCreate` 从 FreeRTOS 堆分配） |
| **数据拷贝** | `memcpy` 逐字节拷贝到每个订阅者的缓冲区 | `memcpy` 值传递，发送时拷贝入队，接收时拷贝出队 |
| **使用场景** | 模块间解耦，如"底盘数据"→多个模块各自订阅 | 任务间同步/通信，如"传感器任务→控制任务" |

### 核心区别详解

#### 1. 通信范式：广播 vs 信箱

- **FreeRTOS Queue** 是**信箱模型**：A 往信箱放信，B 从信箱取信，信只有一份，取走就没了
- **Message Center** 是**广播模型**：A 往广播站发消息，所有调到这个频道的 B/C/D 都能收到各自的一份副本

这意味着：FreeRTOS Queue 天然是**1:1**的，要实现广播需要为每个接收者创建独立的 Queue；而 Message Center 天然是**1:N**的，发布者无需关心有多少订阅者。

#### 2. 阻塞 vs 轮询

- **FreeRTOS** 的 `xQueueReceive()` 可以**阻塞等待**：

  ```c
  // 任务挂起，直到队列中有数据，不占 CPU
  xQueueReceive(xQueue, &data, portMAX_DELAY);
  ```

- **Message Center** 的 `SubGetMessage()` **立即返回**，调用者必须自己轮询：

  ```c
  // 必须在任务循环中反复调用
  if (SubGetMessage(sub, &data)) {
      // 处理数据
  }
  ```

  FreeRTOS 的阻塞机制是 RTOS 的核心优势——任务挂起时不消耗 CPU，数据到来时由调度器唤醒。Message Center 则依赖调用者自行轮询，浪费 CPU 周期。

#### 3. 线程安全

- **FreeRTOS Queue** 自带临界区保护，多任务并发安全，还提供 ISR 专用变体（`xQueueSendFromISR`）
- **Message Center 完全没有并发保护**。如果两个任务同时 `PubPushMessage` 或一个 push 一个 get，数据可能损坏

  在 RM 场景下因为每个话题通常只有一个发布者且在不同任务周期调用，问题不易暴露，但这是一个隐患。修复方式是在 push/get 中加入临界区保护：

  ```c
  taskENTER_CRITICAL();
  memcpy(data_ptr, sub->queue[sub->front_idx], sub->data_len);
  sub->front_idx = (sub->front_idx + 1) % QUEUE_SIZE;
  sub->temp_size--;
  taskEXIT_CRITICAL();
  ```

#### 4. 队列长度的灵活性

- **FreeRTOS** 每个 Queue 可以独立设置长度，5 深或 10 深随需而定
- **Message Center** 所有话题共享 `QUEUE_SIZE=1`，想要自定义需要改宏并重新编译全部

  当前 `QUEUE_SIZE=1` 意味着每个订阅者只保留最新一条消息，旧消息被覆盖。如果某个订阅者处理较慢，可能丢失中间状态。

#### 5. 内存管理

- **FreeRTOS Queue** 创建时一次性分配所有内存（队列项数 × 项大小），无碎片问题
- **Message Center** 大量使用 `malloc`：每个订阅者、每个队列槽位都是独立分配，在嵌入式长期运行环境中存在**内存碎片**风险

### 对比示例

**FreeRTOS Queue 实现"底盘数据广播"：**

```c
// 需要为每个接收者手动创建队列
QueueHandle_t chassis_queue_ctrl = xQueueCreate(1, sizeof(ChassisData));
QueueHandle_t chassis_queue_ui   = xQueueCreate(1, sizeof(ChassisData));
QueueHandle_t chassis_queue_log  = xQueueCreate(1, sizeof(ChassisData));

// 发送时需要手动逐个推送
xQueueOverwrite(chassis_queue_ctrl, &data);
xQueueOverwrite(chassis_queue_ui,   &data);
xQueueOverwrite(chassis_queue_log,  &data);

// 接收方各自阻塞等待
xQueueReceive(chassis_queue_ctrl, &recv, portMAX_DELAY);
```

**Message Center 实现"底盘数据广播"：**

```c
// 注册，自动绑定
Publisher_t*  pub  = PubRegister("chassis", sizeof(ChassisData));
Subscriber_t* sub1 = SubRegister("chassis", sizeof(ChassisData));
Subscriber_t* sub2 = SubRegister("chassis", sizeof(ChassisData));

// 发布一次，所有订阅者自动收到
PubPushMessage(pub, &data);

// 各订阅者各自获取
SubGetMessage(sub1, &recv1);
SubGetMessage(sub2, &recv2);
```

---

## 总结

| | Message Center | FreeRTOS Queue |
|---|---|---|
| **定位** | 上层解耦抽象 | 底层通信原语 |
| **优势** | 模块零依赖、一对多广播、代码简洁 | 线程安全、阻塞等待、灵活配置 |
| **劣势** | 无线程安全、无阻塞、队列长度固定 | 收发紧耦合、广播需手动管理多队列 |

Message Center 是在 FreeRTOS 之上用 PubSub 模式做的一层**解耦抽象**，牺牲了阻塞等待和线程安全，换来了模块间的零依赖。FreeRTOS Queue 则是底层的、安全的、阻塞式的点对点通信原语。两者不在同一抽象层，Message Center 的底层队列机制完全可以用 FreeRTOS Queue 替代来实现，以获得线程安全和阻塞能力。xihufa
