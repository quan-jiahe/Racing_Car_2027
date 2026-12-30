/*********************************************************************************************************************
* CYT4BB Opensource Library 即（ CYT4BB 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 CYT4BB 开源库的一部分
*
* CYT4BB 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          zf_driver_can
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          IAR 9.40.1
* 适用平台          CYT4BB
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2026-11-26        pudding            first version
* 2026-12-28        deepseek           新增 CAN 协议模式切换接口  can_write_frame 兼容经典 CAN 与 CAN FD
********************************************************************************************************************/

#ifndef _zf_driver_can_h_
#define _zf_driver_can_h_

#include "zf_common_typedef.h"
#include "canfd/cy_canfd.h"

#define CANFD_STD_FILTER_NUM   (16)                                             // 标准帧滤波器个数  与对齐接口的 0~15 编号一致
#define CANFD_EXT_FILTER_NUM   (2 )                                             // 扩展帧滤波器个数
#define CANFD_DATA_LENGTH_MAX  (64)                                             // CAN FD 单帧最大字节数  同时作为接收缓冲区大小

#ifndef ZF_SUCCESS
#define ZF_SUCCESS             (1)                                              // 函数执行成功
#endif

#ifndef ZF_FAIL
#define ZF_FAIL                (0)                                              // 函数执行失败
#endif

typedef enum                                                                    // 枚举 CANFD 帧模式  此枚举定义不允许用户修改
{
    CANFD_MODE_STANDARD = 0,                                                    // 标准帧  11 位 ID

    CANFD_MODE_EXTENDED = 1,                                                    // 扩展帧  29 位 ID  默认模式
}canfd_mode_enum;

typedef enum                                                                    // 枚举 CAN 协议模式  此枚举定义不允许用户修改
{
    CANFD_PROTOCOL_CLASSIC = 0,                                                 // 经典 CAN 2.0 数据帧  FDF = 0  单帧最多 8 字节

    CANFD_PROTOCOL_FD = 1,                                                      // CAN FD 数据帧  FDF = 1  BRS = 0  单帧最多 64 字节
}canfd_protocol_enum;

// CYT4BB7 两个 CANFD 各有 4 个通道，共 8 个通道。发送引脚和接收引脚必须属于同一通道。
typedef enum                                                                    // 枚举 CANFD 通道  此枚举定义不允许用户修改
{
    CANFD_0_CH0,

    CANFD_0_CH1,

    CANFD_0_CH2,

    CANFD_0_CH3,

    CANFD_1_CH0,

    CANFD_1_CH1,

    CANFD_1_CH2,

    CANFD_1_CH3,
}can_index_enum;

typedef enum                                                                    // 枚举 CANFD 发送引脚  此枚举定义不允许用户修改
{
    CANFD0_CH0_TX_P02_0, CANFD0_CH0_TX_P08_0,                                   // CANFD0 通道0 发送引脚 P2_0/P8_0

    CANFD0_CH1_TX_P00_2,                                                        // CANFD0 通道1 发送引脚 P0_2

    CANFD0_CH2_TX_P06_2, CANFD0_CH2_TX_P12_0,                                   // CANFD0 通道2 发送引脚 P6_2/P12_0

    CANFD0_CH3_TX_P03_0,                                                        // CANFD0 通道3 发送引脚 P3_0

    CANFD1_CH0_TX_P14_0, CANFD1_CH0_TX_P23_0,                                   // CANFD1 通道0 发送引脚 P14_0/P23_0

    CANFD1_CH1_TX_P12_4, CANFD1_CH1_TX_P17_0,                                   // CANFD1 通道1 发送引脚 P12_4/P17_0

    CANFD1_CH2_TX_P18_6,                                                        // CANFD1 通道2 发送引脚 P18_6

    CANFD1_CH3_TX_P15_0, CANFD1_CH3_TX_P19_0,                                   // CANFD1 通道3 发送引脚 P15_0/P19_0
}can_tx_pin_enum;

typedef enum                                                                    // 枚举 CANFD 接收引脚  此枚举定义不允许用户修改
{
    CANFD0_CH0_RX_P02_1, CANFD0_CH0_RX_P08_1,                                   // CANFD0 通道0 接收引脚 P2_1/P8_1

    CANFD0_CH1_RX_P00_3,                                                        // CANFD0 通道1 接收引脚 P0_3

    CANFD0_CH2_RX_P06_3, CANFD0_CH2_RX_P12_1,                                   // CANFD0 通道2 接收引脚 P6_3/P12_1

    CANFD0_CH3_RX_P03_1,                                                        // CANFD0 通道3 接收引脚 P3_1

    CANFD1_CH0_RX_P14_1, CANFD1_CH0_RX_P23_1,                                   // CANFD1 通道0 接收引脚 P14_1/P23_1

    CANFD1_CH1_RX_P12_5, CANFD1_CH1_RX_P17_1,                                   // CANFD1 通道1 接收引脚 P12_5/P17_1

    CANFD1_CH2_RX_P18_7,                                                        // CANFD1 通道2 接收引脚 P18_7

    CANFD1_CH3_RX_P15_1, CANFD1_CH3_RX_P19_1,                                   // CANFD1 通道3 接收引脚 P15_1/P19_1
}can_rx_pin_enum;

#define CAN_FLAG_RX_INTERRUPT       (CANFD_CH_M_TTCAN_IR_RF0N_Msk)            // 接收 FIFO 新帧
#define CAN_FLAG_TX_INTERRUPT       (CANFD_CH_M_TTCAN_IR_TC_Msk)              // 发送完成
#define CAN_FLAG_RX_FIFO_WATERMARK  (CANFD_CH_M_TTCAN_IR_RF0W_Msk)            // 接收 FIFO 达到水位
#define CAN_FLAG_RX_FIFO_FULL       (CANFD_CH_M_TTCAN_IR_RF0F_Msk)            // 接收 FIFO 满
#define CAN_FLAG_RX_FIFO_LOST       (CANFD_CH_M_TTCAN_IR_RF0L__Msk)           // 接收 FIFO 溢出丢帧
#define CAN_FLAG_TX_CANCEL          (CANFD_CH_M_TTCAN_IR_TCF_Msk)             // 发送取消完成
#define CAN_FLAG_TIMEOUT            (CANFD_CH_M_TTCAN_IR_TOO_Msk)             // 超时
#define CAN_FLAG_RAM_ACCESS_FAIL    (CANFD_CH_M_TTCAN_IR_MRAF_Msk)            // 报文 RAM 访问失败
#define CAN_FLAG_ERROR_LOG_OVERFLOW (CANFD_CH_M_TTCAN_IR_ELO_Msk)             // 错误记录溢出
#define CAN_FLAG_ERROR_PASSIVE      (CANFD_CH_M_TTCAN_IR_EP__Msk)             // 错误被动
#define CAN_FLAG_WARNING            (CANFD_CH_M_TTCAN_IR_EW__Msk)             // 错误计数达到警告
#define CAN_FLAG_BUS_OFF            (CANFD_CH_M_TTCAN_IR_BO__Msk)             // 总线关闭
#define CAN_FLAG_WATCHDOG           (CANFD_CH_M_TTCAN_IR_WDI_Msk)             // 报文 RAM 看门狗
#define CAN_FLAG_PROTOCOL_ARB       (CANFD_CH_M_TTCAN_IR_PEA_Msk)             // 仲裁段协议错误
#define CAN_FLAG_PROTOCOL_DATA      (CANFD_CH_M_TTCAN_IR_PED_Msk)             // 数据段协议错误
#define CAN_FLAG_IR_MASK            (0x1FFFFFFFu)                             // IR 里可清除的中断标志  不含节点状态位
#define CAN_FLAG_NODE_WARNING       (1u << 29)                                // 本机错误计数达到警告
#define CAN_FLAG_NODE_ERROR_PASSIVE (1u << 30)                                // 本机处于错误被动
#define CAN_FLAG_NODE_BUS_OFF       (1u << 31)                                // 本机处于总线关闭

typedef struct
{
    uint32  id;                                                                 // 帧 ID  标准帧 11 位  扩展帧 29 位
    uint32  len;                                                                // 单帧数据字节数  0~64 支持不定长发送
    uint8   data[CANFD_DATA_LENGTH_MAX];                                        // 单帧数据  最长 64 字节
}can_frame_struct;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN 发送一帧数据
// 参数说明     canfd_n         CANFD 通道
// 参数说明     *frame          需要发送的帧缓冲指针
// 返回参数     uint8           ZF_FAIL-失败 ZF_SUCCESS-成功
// 使用示例     can_write_frame(CANFD_0_CH0, &frame);
// 备注信息     支持经典 CAN 与 CAN FD 数据帧  由 can_set_protocol 设置当前协议模式
//             can_init 后默认 CAN FD（FDF = 1、BRS = 0）  经典 CAN 模式 FDF = 0
//             帧格式由 canfd_mode_set 设置  默认扩展帧
//             超时时间由 can_set_timeout_ms 设置  默认 1000 ms  等待发送缓冲 0 空闲
//             单帧长度由 frame->len 决定  经典 CAN 最多 8 字节  CAN FD 最多 64 字节
//             CAN FD 非标准长度按 CAN FD 规则向上取整并补 0
//-------------------------------------------------------------------------------------------------------------------
uint8 can_write_frame (can_index_enum canfd_n, const can_frame_struct *frame);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN 阻塞读一个帧
// 参数说明     canfd_n         CANFD 通道
// 参数说明     *frame          读出指针
// 返回参数     uint8           ZF_FAIL-失败 ZF_SUCCESS-成功
// 使用示例     can_read_frame(CANFD_0_CH0, &frame);
// 备注信息     无数据时一直等待  直到收到一帧
//-------------------------------------------------------------------------------------------------------------------
uint8 can_read_frame (can_index_enum canfd_n, can_frame_struct *frame);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN 查询读一个帧
// 参数说明     canfd_n         CANFD 通道
// 参数说明     *frame          读出指针
// 返回参数     uint8           ZF_FAIL-失败 ZF_SUCCESS-成功
// 使用示例     can_query_frame(CANFD_0_CH0, &frame);
// 备注信息     无数据时立即返回失败
//-------------------------------------------------------------------------------------------------------------------
uint8 can_query_frame (can_index_enum canfd_n, can_frame_struct *frame);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取 CAN 中断标志和节点错误状态
// 参数说明     canfd_n         CANFD 通道
// 返回参数     uint32          IR 中断标志与 CAN_FLAG_NODE_* 状态
// 使用示例     uint32 flag = can_flag_get(CANFD_0_CH0);
// 备注信息     CAN_FLAG_NODE_* 反映当前节点状态
//-------------------------------------------------------------------------------------------------------------------
uint32 can_flag_get (can_index_enum canfd_n);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清除 CAN 中断标志和节点错误状态
// 参数说明     canfd_n         CANFD 通道
// 参数说明     status          需要清除的标志
// 返回参数     void            无
// 使用示例     can_flag_clear(CANFD_0_CH0, CAN_FLAG_NODE_BUS_OFF);
// 备注信息     清除总线关闭时取消未完成发送并请求恢复节点
//             错误被动和警告随错误计数变化，成功收发后由硬件退出
//-------------------------------------------------------------------------------------------------------------------
void can_flag_clear (can_index_enum canfd_n, uint32 status);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送中断开关
// 参数说明     canfd_n         CANFD 通道
// 参数说明     status          0-关 1-开
// 返回参数     void            无
// 使用示例     can_tx_interrupt(CANFD_0_CH0, 1);
// 备注信息     无
//-------------------------------------------------------------------------------------------------------------------
void can_tx_interrupt (can_index_enum canfd_n, uint32 status);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     接收中断开关
// 参数说明     canfd_n         CANFD 通道
// 参数说明     status          0-关 1-开
// 返回参数     void            无
// 使用示例     can_rx_interrupt(CANFD_0_CH0, 1);
// 备注信息     中断服务里调用 canfd_isr_handler
//-------------------------------------------------------------------------------------------------------------------
void can_rx_interrupt (can_index_enum canfd_n, uint32 status);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN 配置标准帧过滤器
// 参数说明     canfd_n         CANFD 通道
// 参数说明     filter_index    过滤器索引  0~15
// 参数说明     filter_id       过滤器 ID  11 位
// 参数说明     filter_mask     过滤器掩码  11 位
// 返回参数     void            无
// 使用示例     can_set_filter(CANFD_0_CH0, 0, 0x123, 0x7FF);
// 备注信息     仅配置标准帧
//             调用后未匹配的标准帧不再接收
//-------------------------------------------------------------------------------------------------------------------
void can_set_filter (can_index_enum canfd_n, uint32 filter_index, uint32 filter_id, uint32 filter_mask);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置 CANFD 发送帧模式
// 参数说明     canfd_n         CANFD 通道
// 参数说明     mode            帧模式  见 canfd_mode_enum
// 返回参数     void            无
// 使用示例     canfd_mode_set(CANFD_0_CH0, CANFD_MODE_STANDARD);
// 备注信息     默认扩展帧  CANFD 协议保持不变  仅切换标准帧/扩展帧格式
//-------------------------------------------------------------------------------------------------------------------
void canfd_mode_set (can_index_enum canfd_n, canfd_mode_enum mode);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CYT4BB 扩展接口  配置标准帧或扩展帧过滤器
// 参数说明     canfd_n         CANFD 通道
// 参数说明     filter_n        滤波器编号  标准帧 0~15  扩展帧 0~1
// 参数说明     id              滤波 ID
// 参数说明     mask            滤波掩码  (接收 ID & mask) == (id & mask) 时接收
// 参数说明     ide             0 标准帧  1 扩展帧
// 返回参数     void            无
// 使用示例     canfd_set_filter(CANFD_0_CH0, 0, 0x12345678, 0x1FFFFFFF, 1);
// 备注信息     CYT4BB 扩展接口  扩展帧过滤使用此接口
//             标准帧过滤也可使用此接口
//             第一次调用会关闭上电默认的全接收  配置期间通道会短暂退出总线
//-------------------------------------------------------------------------------------------------------------------
void canfd_set_filter (can_index_enum canfd_n, uint8 filter_n, uint32 id, uint32 mask, uint8 ide);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CYT4BB 扩展接口  恢复为接收全部 ID
// 参数说明     canfd_n         CANFD 通道
// 返回参数     void            无
// 使用示例     canfd_filter_accept_all(CANFD_0_CH0);
// 备注信息     标准帧和扩展帧都会接收  配置期间通道会短暂退出总线
//-------------------------------------------------------------------------------------------------------------------
void canfd_filter_accept_all (can_index_enum canfd_n);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CYT4BB 扩展接口  查询通道是否处于总线关闭
// 参数说明     canfd_n         CANFD 通道
// 返回参数     uint8           1 总线关闭  0 未关闭
// 使用示例     canfd_bus_off_check(CANFD_0_CH0);
// 备注信息     无
//-------------------------------------------------------------------------------------------------------------------
uint8 canfd_bus_off_check (can_index_enum canfd_n);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CYT4BB 扩展接口  请求从总线关闭状态恢复
// 参数说明     canfd_n         CANFD 通道
// 返回参数     void            无
// 使用示例     canfd_bus_off_recover(CANFD_0_CH0);
// 备注信息     仅在总线关闭时清除 INIT  恢复还需要总线上出现足够的隐性位
//-------------------------------------------------------------------------------------------------------------------
void canfd_bus_off_recover (can_index_enum canfd_n);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CANFD 中断预处理
// 参数说明     canfd_n         CANFD 通道
// 返回参数     uint8           1 接收中断  0 发送中断或无接收
// 使用示例     canfd_isr_handler(CANFD_0_CH0);
// 备注信息     在对应通道的中断服务函数里调用  用于取出 FIFO 并清标志
//-------------------------------------------------------------------------------------------------------------------
uint8 canfd_isr_handler (can_index_enum canfd_n);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN 设置发送超时时间
// 参数说明     canfd_n         CANFD 通道
// 参数说明     timeout_ms      超时时间  单位 ms
// 返回参数     void            无
// 使用示例     can_set_timeout_ms(CANFD_0_CH0, 1000);
// 备注信息     只作用于 can_write_frame  等待发送缓冲 0 空闲
//-------------------------------------------------------------------------------------------------------------------
void can_set_timeout_ms (can_index_enum canfd_n, uint32 timeout_ms);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN 切换协议模式
// 参数说明     canfd_n         CANFD 通道
// 参数说明     protocol        协议模式  见 canfd_protocol_enum
// 返回参数     void            无
// 使用示例     can_set_protocol(CANFD_0_CH0, CANFD_PROTOCOL_CLASSIC);
// 备注信息     can_init 后默认 CAN FD 模式（FDF = 1、BRS = 0）
//             本接口只切换 can_write_frame 发送的帧类型  不修改波特率和帧格式
//             经典 CAN 模式单帧最多 8 字节  CAN FD 模式单帧最多 64 字节
//-------------------------------------------------------------------------------------------------------------------
void can_set_protocol (can_index_enum canfd_n, canfd_protocol_enum protocol);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN 初始化
// 参数说明     canfd_n         CANFD 通道
// 参数说明     baud            波特率  单位 baud  支持 125000~8000000
// 参数说明     tx_pin          发送引脚
// 参数说明     rx_pin          接收引脚
// 返回参数     void            无
// 使用示例     can_init(CANFD_0_CH0, 500000, CANFD0_CH0_TX_P02_0, CANFD0_CH0_RX_P02_1);
// 备注信息     收发引脚必须属于同一个 CANFD 通道  默认接收全部标准帧和扩展帧
//             can_init 后默认单速率 CAN FD 模式（FDF=1、BRS=0），默认扩展帧
//             可用 can_set_protocol 切换到经典 CAN 模式  单帧长度由 can_frame_struct.len 决定
//             CAN FD 支持 0~64 字节不定长  经典 CAN 支持 0~8 字节
//-------------------------------------------------------------------------------------------------------------------
void can_init (can_index_enum canfd_n, uint32 baud, can_tx_pin_enum tx_pin, can_rx_pin_enum rx_pin);

#endif