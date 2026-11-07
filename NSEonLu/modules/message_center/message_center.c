#include "message_center.h"
#include "main.h"
#include <string.h>
/* 初始化注册，运行只复制：每个订阅者保留最新快照，事件仍用执行token。 */
#define NSE_MAX_SUBSCRIBERS 24u
static Publisher_t topics[MAX_TOPIC_COUNT];
static Subscriber_t subscribers[NSE_MAX_SUBSCRIBERS];
static uint8_t storage[NSE_MAX_SUBSCRIBERS][QUEUE_SIZE][255];
static unsigned topic_count,sub_count;
uint32_t message_center_errors;
Publisher_t *PubRegister(char *name,uint8_t size)
{
    if(!name||!size){message_center_errors++;return NULL;}
    size_t len=0;while(len<=MAX_TOPIC_NAME_LEN && name[len])len++;
    if(!len||len>MAX_TOPIC_NAME_LEN){message_center_errors++;return NULL;}
    for(unsigned i=0;i<topic_count;i++)if(!strcmp(topics[i].topic_name,name)){
        if(topics[i].data_len!=size){message_center_errors++;return NULL;}
        topics[i].pub_registered_flag=1;return &topics[i];
    }
    if(topic_count>=MAX_TOPIC_COUNT){message_center_errors++;return NULL;}
    Publisher_t *p=&topics[topic_count++];memset(p,0,sizeof(*p));
    memcpy(p->topic_name,name,len+1);p->data_len=size;p->pub_registered_flag=1;return p;
}
Subscriber_t *SubRegister(char *name,uint8_t size)
{
    Publisher_t *p=PubRegister(name,size);
    if(!p||sub_count>=NSE_MAX_SUBSCRIBERS){message_center_errors++;return NULL;}
    Subscriber_t *s=&subscribers[sub_count];memset(s,0,sizeof(*s));s->data_len=size;
    for(unsigned i=0;i<QUEUE_SIZE;i++)s->queue[i]=storage[sub_count][i];
    sub_count++;s->next_subs_queue=p->first_subs;p->first_subs=s;return s;
}
uint8_t SubGetMessage(Subscriber_t *s,void *out)
{
    if(!s||!out)return 0;
    uint32_t mask=__get_PRIMASK();__disable_irq();
    if(!s->temp_size){__set_PRIMASK(mask);return 0;}
    memcpy(out,s->queue[s->front_idx],s->data_len);
    s->front_idx=(s->front_idx+1u)%QUEUE_SIZE;s->temp_size--;
    __set_PRIMASK(mask);return 1;
}
uint8_t PubPushMessage(Publisher_t *p,void *data)
{
    if(!p||!data)return 0;
    uint8_t delivered=0;
    for(Subscriber_t *s=p->first_subs;s;s=s->next_subs_queue){
        uint32_t mask=__get_PRIMASK();__disable_irq();
        if(s->temp_size==QUEUE_SIZE){s->front_idx=(s->front_idx+1u)%QUEUE_SIZE;s->temp_size--;}
        memcpy(s->queue[s->back_idx],data,s->data_len);
        s->back_idx=(s->back_idx+1u)%QUEUE_SIZE;s->temp_size++;
        __set_PRIMASK(mask);delivered++;
    }
    return delivered;
}

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#include "message_center.h"
#include "stdlib.h"
#include "string.h"
#include "bsp_log.h"

/* message_center是fake head node,是方便链表编写的技巧,这样就不需要处理链表头的特殊情况 */
static Publisher_t message_center = {
    .topic_name = "Message_Manager",
    .first_subs = NULL,
    .next_topic_node = NULL};

static void CheckName(char *name)
{
    if (strnlen(name, MAX_TOPIC_NAME_LEN + 1) >= MAX_TOPIC_NAME_LEN)
    {
        LOGERROR("EVENT NAME TOO LONG:%s", name);
        while (1)
            ; // 进入这里说明话题名超出长度限制
    }
}

static void CheckLen(uint8_t len1, uint8_t len2)
{
    if (len1 != len2)
    {
        LOGERROR("EVENT LEN NOT SAME:%d,%d", len1, len2);
        while (1)
            ; // 进入这里说明相同话题的消息长度却不同
    }
}

Publisher_t *PubRegister(char *name, uint8_t data_len)
{
    CheckName(name);
    Publisher_t *node = &message_center;
    while (node->next_topic_node) // message_center会直接跳过,不需要特殊处理,这被称作dumb_head(编程技巧)
    {
        node = node->next_topic_node;            // 切换到下一个发布者(话题)结点
        if (strcmp(node->topic_name, name) == 0) // 如果已经注册了相同的话题,直接返回结点指针
        {
            CheckLen(data_len, node->data_len);
            node->pub_registered_flag = 1;
            return node;
        }
    } // 遍历完发现尚未创建name对应的话题
    // 在链表尾部创建新的话题并初始化
    node->next_topic_node = (Publisher_t *)malloc(sizeof(Publisher_t));
    memset(node->next_topic_node, 0, sizeof(Publisher_t));
    node->next_topic_node->data_len = data_len;
    strcpy(node->next_topic_node->topic_name, name);
    node->pub_registered_flag = 1;
    return node->next_topic_node;
}

Subscriber_t *SubRegister(char *name, uint8_t data_len)
{
    Publisher_t *pub = PubRegister(name, data_len); // 查找或创建该话题的发布者
    // 创建新的订阅者结点,申请内存,注意要memset因为新空间不一定是空的,可能有之前留存的垃圾值
    Subscriber_t *ret = (Subscriber_t *)malloc(sizeof(Subscriber_t));
    memset(ret, 0, sizeof(Subscriber_t));
    // 对新建的Subscriber进行初始化
    ret->data_len = data_len; // 设定数据长度
    for (size_t i = 0; i < QUEUE_SIZE; ++i)
    { // 给消息队列的每一个元素分配空间,queue里保存的实际上是数据执指针,这样可以兼容不同的数据长度
        ret->queue[i] = malloc(data_len);
    }
    // 如果是第一个订阅者,特殊处理一下,将first_subs指针指向新建的订阅者(详见文档)
    if (pub->first_subs == NULL)
    {
        pub->first_subs = ret;
        return ret;
    }
    // 若该话题已经有订阅者, 遍历订阅者链表,直到到达尾部
    Subscriber_t *sub = pub->first_subs; // 作为iterator
    while (sub->next_subs_queue)         // 遍历订阅了该话题的订阅者链表
    {
        sub = sub->next_subs_queue; // 移动到下一个订阅者,遇到空指针停下,说明到了链表尾部
    }
    sub->next_subs_queue = ret; // 把刚刚创建的订阅者接上
    return ret;
}

/* 如果队列为空,会返回0;成功获取数据,返回1;后续可以做更多的修改,比如剩余消息数目等 */
uint8_t SubGetMessage(Subscriber_t *sub, void *data_ptr)
{
    if (sub->temp_size == 0)
    {
        return 0;
    }
    memcpy(data_ptr, sub->queue[sub->front_idx], sub->data_len);
    sub->front_idx = (sub->front_idx++) % QUEUE_SIZE; // 队列头索引增加
    sub->temp_size--;                                 // pop一个数据,长度减1
    return 1;
}

uint8_t PubPushMessage(Publisher_t *pub, void *data_ptr)
{
    static Subscriber_t *iter;
    iter = pub->first_subs; // iter作为订阅者指针,遍历订阅该话题的所有订阅者;如果为空说明遍历结束
    // 遍历订阅了当前话题的所有订阅者,依次填入最新消息
    while (iter)
    {
        if (iter->temp_size == QUEUE_SIZE) // 如果队列已满,则需要删除最老的数据(头部),再填入
        {
            // 队列头索引前移动,相当于抛弃前一个位置的数据,被抛弃的位置稍后会被写入新的数据
            iter->front_idx = (iter->front_idx + 1) % QUEUE_SIZE;
            iter->temp_size--; // 相当于出队,size-1
        }
        // 将Pub的数据复制到队列的尾部(最新)
        memcpy(iter->queue[iter->back_idx], data_ptr, pub->data_len);
        iter->back_idx = (iter->back_idx + 1) % QUEUE_SIZE; // 队列尾部前移
        iter->temp_size++;                                  // 入队,size+1

        iter = iter->next_subs_queue; // 访问下一个订阅者
    }
    return 1;
}
#endif
