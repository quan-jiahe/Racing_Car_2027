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

#include "system/system_cyt4bb.h"
#include "sysclk/cy_sysclk.h"
#include "gpio/cy_gpio.h"
#include "zf_common_interrupt.h"
#include "zf_common_debug.h"
#include "zf_driver_delay.h"
#include "zf_driver_can.h"

#define CANFD_CLOCK_FREQ       (CY_INITIAL_TARGET_PERI_FREQ)
#define CANFD_DIVIDER_NUM      (15u)                                            
#define CANFD_DIVIDER_VALUE    (0u)                                             
#define CANFD_CHANNEL_NUM      (8u)                                             
#define CANFD_RX_FIFO_NUM      (8u)                                             
#define CANFD_RX_BUFFER_SIZE   (8u)                                             
#define CANFD_RX_ELEMENT_WORD  (18u)                                            
#define CANFD_USE_ISR          (CPUIntIdx6_IRQn)

void canfd0_ch0_isr(void);

void canfd0_ch1_isr(void);

void canfd0_ch2_isr(void);

void canfd0_ch3_isr(void);

void canfd1_ch0_isr(void);

void canfd1_ch1_isr(void);

void canfd1_ch2_isr(void);

void canfd1_ch3_isr(void);

typedef struct
{
    volatile stc_GPIO_PRT_t *rx_port;
    uint8                   rx_pin;
    en_hsiom_sel_t          rx_hsiom;
    can_index_enum        rx_channel;
    volatile stc_GPIO_PRT_t *tx_port;
    uint8                   tx_pin;
    en_hsiom_sel_t          tx_hsiom;
    can_index_enum        tx_channel;
}canfd_pin_config_struct;

typedef struct
{
    can_frame_struct msg[CANFD_RX_BUFFER_SIZE];
    uint8              head;
    uint8              tail;
    uint8              count;
}canfd_rx_ring_struct;

static void(*canfd_isr_func[CANFD_CHANNEL_NUM])(void) =
{
    canfd0_ch0_isr, canfd0_ch1_isr, canfd0_ch2_isr, canfd0_ch3_isr,
    canfd1_ch0_isr, canfd1_ch1_isr, canfd1_ch2_isr, canfd1_ch3_isr
};

static volatile stc_CANFD_CH_t *canfd_ch[CANFD_CHANNEL_NUM] =
{
    (volatile stc_CANFD_CH_t *)&CANFD0->CH[0],
    (volatile stc_CANFD_CH_t *)&CANFD0->CH[1],
    (volatile stc_CANFD_CH_t *)&CANFD0->CH[2],
    (volatile stc_CANFD_CH_t *)&CANFD0->CH[3],
    (volatile stc_CANFD_CH_t *)&CANFD1->CH[0],
    (volatile stc_CANFD_CH_t *)&CANFD1->CH[1],
    (volatile stc_CANFD_CH_t *)&CANFD1->CH[2],
    (volatile stc_CANFD_CH_t *)&CANFD1->CH[3]
};

static const en_clk_dst_t canfd_pclk[CANFD_CHANNEL_NUM] =
{
    PCLK_CANFD0_CLOCK_CAN0,
    PCLK_CANFD0_CLOCK_CAN1,
    PCLK_CANFD0_CLOCK_CAN2,
    PCLK_CANFD0_CLOCK_CAN3,
    PCLK_CANFD1_CLOCK_CAN0,
    PCLK_CANFD1_CLOCK_CAN1,
    PCLK_CANFD1_CLOCK_CAN2,
    PCLK_CANFD1_CLOCK_CAN3
};

static const cy_en_intr_t canfd_irqn[CANFD_CHANNEL_NUM] =
{
    canfd_0_interrupts0_0_IRQn,
    canfd_0_interrupts0_1_IRQn,
    canfd_0_interrupts0_2_IRQn,
    canfd_0_interrupts0_3_IRQn,
    canfd_1_interrupts0_0_IRQn,
    canfd_1_interrupts0_1_IRQn,
    canfd_1_interrupts0_2_IRQn,
    canfd_1_interrupts0_3_IRQn
};

static const cy_stc_id_filter_t canfd_sid_filter_init[CANFD_STD_FILTER_NUM] =
{
    CANFD_CONFIG_STD_ID_FILTER_RANGE(0x000u, 0x7FFu, CY_CANFD_ID_FILTER_ELEMNT_CONFIG_STORE_RXFIFO0),
    {0},
    {0},
    {0},
    {0},
    {0},
    {0},
    {0},
    {0},
    {0},
    {0},
    {0},
    {0},
    {0},
    {0},
    {0}
};

static const cy_stc_extid_filter_t canfd_ext_filter_init[CANFD_EXT_FILTER_NUM] =
{
    CANFD_CONFIG_EXT_ID_FILTER_RANGE(0x00000000u, 0x1FFFFFFFu, CY_CANFD_ID_FILTER_ELEMNT_CONFIG_STORE_RXFIFO0),
    {0}
};

static const uint8 canfd_dlc_len_table[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

static canfd_rx_ring_struct canfd_rx_ring[CANFD_CHANNEL_NUM];
static uint8 canfd_ready[CANFD_CHANNEL_NUM] = {0};
static uint32 can_timeout_ms[CANFD_CHANNEL_NUM] = {0};
static uint8 canfd_accept_all[CANFD_CHANNEL_NUM] = {0};
static canfd_mode_enum canfd_mode[CANFD_CHANNEL_NUM] =
{
    CANFD_MODE_EXTENDED, CANFD_MODE_EXTENDED, CANFD_MODE_EXTENDED, CANFD_MODE_EXTENDED,
    CANFD_MODE_EXTENDED, CANFD_MODE_EXTENDED, CANFD_MODE_EXTENDED, CANFD_MODE_EXTENDED
};
static canfd_protocol_enum canfd_protocol[CANFD_CHANNEL_NUM] =                    // 各通道协议模式  上电默认 CAN FD
{
    CANFD_PROTOCOL_FD, CANFD_PROTOCOL_FD, CANFD_PROTOCOL_FD, CANFD_PROTOCOL_FD,
    CANFD_PROTOCOL_FD, CANFD_PROTOCOL_FD, CANFD_PROTOCOL_FD, CANFD_PROTOCOL_FD
};
static uint8 canfd_clock_ready = 0;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN DLC 转换为字节数
// 参数说明     dlc             CAN DLC 编码
// 返回参数     uint8           数据字节数
// 使用示例     len = canfd_dlc_to_len(8);
// 备注信息     内部函数  用户无需关心
//-------------------------------------------------------------------------------------------------------------------
static uint8 canfd_dlc_to_len (uint8 dlc)
{
    if(dlc > 15)
    {
        dlc = 15;
    }

    return canfd_dlc_len_table[dlc];
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     单包字节数转换为 CAN DLC
// 参数说明     data_len        单包字节数  0~64
// 返回参数     uint8           DLC 编码  超过 64 返回 0xFF
// 使用示例     dlc = canfd_len_to_dlc(16);
// 备注信息     内部函数  用户无需关心  非标准长度按 CAN FD 规则向上取整
//-------------------------------------------------------------------------------------------------------------------
static uint8 canfd_len_to_dlc (uint8 data_len)
{
    uint8 dlc;

    if(data_len <= 8u)
    {
        dlc = data_len;
    }
    else if(data_len <= 12u)
    {
        dlc = 9u;
    }
    else if(data_len <= 16u)
    {
        dlc = 10u;
    }
    else if(data_len <= 20u)
    {
        dlc = 11u;
    }
    else if(data_len <= 24u)
    {
        dlc = 12u;
    }
    else if(data_len <= 32u)
    {
        dlc = 13u;
    }
    else if(data_len <= 48u)
    {
        dlc = 14u;
    }
    else if(data_len <= 64u)
    {
        dlc = 15u;
    }
    else
    {
        dlc = 0xFFu;
    }

    return dlc;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算 CAN 位时间寄存器值
// 参数说明     clock_hz        CAN 内核时钟  单位 Hz
// 参数说明     baud            目标波特率  单位 Hz
// 参数说明     data_phase      1 数据段  0 仲裁段
// 参数说明     bitrate         位时间输出
// 参数说明     tseg1_real      实际 time segment 1  含传播段和相位缓冲段 1
// 参数说明     prescaler_real  实际预分频
// 返回参数     uint8           1 计算成功  0 无法整除得到目标波特率
// 使用示例     canfd_calc_bitrate(CANFD_CLOCK_FREQ, 500000, 0, &bitrate, &tseg1, &prescaler);
// 备注信息     内部函数  用户无需关心  采样点约 80%
//-------------------------------------------------------------------------------------------------------------------
static uint8 canfd_calc_bitrate (uint32 clock_hz, uint32 baud, uint8 data_phase, cy_stc_canfd_bitrate_t *bitrate, uint32 *tseg1_real, uint32 *prescaler_real)
{
    uint32 prescaler;
    uint32 tq_total;
    uint32 tseg1;
    uint32 tseg2;
    uint32 sjw;
    uint32 sample_point;
    uint32 max_prescaler;
    uint32 max_tseg1;
    uint32 max_tseg2;
    uint32 min_tq;
    uint32 max_tq;
    uint32 product;

    if((baud == 0) || (clock_hz == 0) || (bitrate == 0))
    {
        return 0;
    }

    if(data_phase)
    {
        max_prescaler = 32;

        max_tseg1 = 32;

        max_tseg2 = 16;

        min_tq = 5;
    }
    else
    {
        max_prescaler = 512;

        max_tseg1 = 256;

        max_tseg2 = 128;

        min_tq = 8;
    }

    max_tq = 1u + max_tseg1 + max_tseg2;

    for(prescaler = 1; prescaler <= max_prescaler; prescaler ++)
    {
        if(baud > (0xFFFFFFFFu / prescaler))
        {
            continue;
        }

        product = baud * prescaler;

        if((clock_hz % product) != 0)
        {
            continue;
        }

        tq_total = clock_hz / product;

        if((tq_total < min_tq) || (tq_total > max_tq))
        {
            continue;
        }

        sample_point = (tq_total * 4u) / 5u;                                    // 采样点约 80%

        tseg1 = sample_point - 1u;

        tseg2 = tq_total - 1u - tseg1;

        if((tseg1 < 2u) || (tseg1 > max_tseg1) || (tseg2 < 1u) || (tseg2 > max_tseg2))
        {
            continue;
        }

        sjw = tseg2;

        if(sjw > 16u)
        {
            sjw = 16u;
        }

        bitrate->prescaler = (uint16)(prescaler - 1u);

        bitrate->timeSegment1 = (uint8)(tseg1 - 1u);

        bitrate->timeSegment2 = (uint8)(tseg2 - 1u);

        bitrate->syncJumpWidth = (uint8)(sjw - 1u);

        if(tseg1_real != 0)
        {
            *tseg1_real = tseg1;
        }

        if(prescaler_real != 0)
        {
            *prescaler_real = prescaler;
        }

        return 1;
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     进入 CAN 配置模式
// 参数说明     ch              CANFD 通道寄存器
// 返回参数     uint8           1 进入成功  0 超时
// 使用示例     canfd_config_lock(CANFD_0_CH0);
// 备注信息     内部函数  用户无需关心
//-------------------------------------------------------------------------------------------------------------------
static uint8 canfd_config_lock (volatile stc_CANFD_CH_t *ch)
{
    uint32 timeout;

    timeout = 1000000;

    ch->M_TTCAN.unCCCR.stcField.u1INIT = 1;                                     // 请求进入初始化

    while((ch->M_TTCAN.unCCCR.stcField.u1INIT == 0) && (timeout != 0))
    {
        timeout --;
    }

    if(timeout == 0)
    {
        return 0;
    }

    ch->M_TTCAN.unCCCR.stcField.u1CCE = 1;                                      // 允许改写配置寄存器

    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     退出 CAN 配置模式并重新参与总线
// 参数说明     ch              CANFD 通道寄存器
// 返回参数     void            无
// 使用示例     canfd_config_unlock(CANFD_0_CH0);
// 备注信息     内部函数  用户无需关心
//-------------------------------------------------------------------------------------------------------------------
static void canfd_config_unlock (volatile stc_CANFD_CH_t *ch)
{
    uint32 timeout;

    timeout = 1000000;

    ch->M_TTCAN.unCCCR.stcField.u1INIT = 0;

    while((ch->M_TTCAN.unCCCR.stcField.u1INIT != 0) && (timeout != 0))
    {
        timeout --;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取标准帧滤波器在报文 RAM 中的地址
// 参数说明     ch              CANFD 通道寄存器
// 返回参数     cy_stc_id_filter_t *    滤波器首地址
// 使用示例     filter = canfd_sid_filter_ram(CANFD_0_CH0);
// 备注信息     内部函数  用户无需关心
//-------------------------------------------------------------------------------------------------------------------
static cy_stc_id_filter_t *canfd_sid_filter_ram (volatile stc_CANFD_CH_t *ch)
{
    uint32 address;

    address = ((uint32) ch & 0xFFFF0000ul) + (uint32) CY_CANFD_MSGRAM_START;

    address += ((uint32) ch->M_TTCAN.unSIDFC.stcField.u14FLSSA << 2);

    return(cy_stc_id_filter_t *) address;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取扩展帧滤波器在报文 RAM 中的地址
// 参数说明     ch              CANFD 通道寄存器
// 返回参数     cy_stc_extid_filter_t * 滤波器首地址
// 使用示例     filter = canfd_ext_filter_ram(CANFD_0_CH0);
// 备注信息     内部函数  用户无需关心
//-------------------------------------------------------------------------------------------------------------------
static cy_stc_extid_filter_t *canfd_ext_filter_ram (volatile stc_CANFD_CH_t *ch)
{
    uint32 address;

    address = ((uint32) ch & 0xFFFF0000ul) + (uint32) CY_CANFD_MSGRAM_START;

    address += ((uint32) ch->M_TTCAN.unXIDFC.stcField.u14FLESA << 2);

    return(cy_stc_extid_filter_t *) address;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     关闭全部接收滤波器
// 参数说明     ch              CANFD 通道寄存器
// 返回参数     void            无
// 使用示例     canfd_filter_clear(CANFD_0_CH0);
// 备注信息     内部函数  用户无需关心
//-------------------------------------------------------------------------------------------------------------------
static void canfd_filter_clear (volatile stc_CANFD_CH_t *ch)
{
    cy_stc_id_filter_t *sid;
    cy_stc_extid_filter_t *ext;
    cy_stc_id_filter_t sid_zero = {0};
    cy_stc_extid_filter_t ext_zero = {0};
    uint8 index;

    sid = canfd_sid_filter_ram(ch);

    ext = canfd_ext_filter_ram(ch);

    for(index = 0; index < CANFD_STD_FILTER_NUM; index ++)
    {
        sid[index] = sid_zero;
    }

    for(index = 0; index < CANFD_EXT_FILTER_NUM; index ++)
    {
        ext[index] = ext_zero;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     写回全接收滤波器
// 参数说明     ch              CANFD 通道寄存器
// 返回参数     void            无
// 使用示例     canfd_filter_write_accept_all(CANFD_0_CH0);
// 备注信息     内部函数  用户无需关心
//-------------------------------------------------------------------------------------------------------------------
static void canfd_filter_write_accept_all (volatile stc_CANFD_CH_t *ch)
{
    cy_stc_id_filter_t sid = CANFD_CONFIG_STD_ID_FILTER_RANGE(0x000u, 0x7FFu, CY_CANFD_ID_FILTER_ELEMNT_CONFIG_STORE_RXFIFO0);

    cy_stc_extid_filter_t ext = CANFD_CONFIG_EXT_ID_FILTER_RANGE(0x00000000u, 0x1FFFFFFFu, CY_CANFD_ID_FILTER_ELEMNT_CONFIG_STORE_RXFIFO0);

    canfd_filter_clear(ch);

    canfd_sid_filter_ram(ch)[0] = sid;

    canfd_ext_filter_ram(ch)[0] = ext;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按经典掩码写一条接收滤波器
// 参数说明     ch              CANFD 通道寄存器
// 参数说明     filter_n        滤波器编号
// 参数说明     id              滤波 ID
// 参数说明     mask            滤波掩码  为 1 的位参与比较
// 参数说明     ide             0 标准帧  1 扩展帧
// 返回参数     void            无
// 使用示例     canfd_filter_write(CANFD_0_CH0, 0, 0x123, 0x7FF, 0);
// 备注信息     内部函数  用户无需关心
//-------------------------------------------------------------------------------------------------------------------
static void canfd_filter_write (volatile stc_CANFD_CH_t *ch, uint8 filter_n, uint32 id, uint32 mask, uint8 ide)
{
    if(ide == 0)
    {
        cy_stc_id_filter_t filter = CANFD_CONFIG_STD_ID_FILTER_CLASSIC(id, mask, CY_CANFD_ID_FILTER_ELEMNT_CONFIG_STORE_RXFIFO0);

        canfd_sid_filter_ram(ch)[filter_n] = filter;
    }
    else
    {
        cy_stc_extid_filter_t filter = CANFD_CONFIG_EXT_ID_FILTER_CLASSIC(id, mask, CY_CANFD_ID_FILTER_ELEMNT_CONFIG_STORE_RXFIFO0);

        canfd_ext_filter_ram(ch)[filter_n] = filter;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把一帧报文放入软件接收缓冲区
// 参数说明     canfd_n         CANFD 通道
// 参数说明     msg             报文
// 返回参数     void            无
// 使用示例     canfd_rx_push(CANFD_0_CH0, &msg);
// 备注信息     内部函数  用户无需关心  缓冲区满时丢弃新帧
//-------------------------------------------------------------------------------------------------------------------
static void canfd_rx_push (can_index_enum canfd_n, const can_frame_struct *msg)
{
    canfd_rx_ring_struct *ring;

    ring = &canfd_rx_ring[canfd_n];

    if(ring->count >= CANFD_RX_BUFFER_SIZE)
    {
        return;
    }

    ring->msg[ring->head] = *msg;

    ring->head ++;

    if(ring->head >= CANFD_RX_BUFFER_SIZE)
    {
        ring->head = 0;
    }

    ring->count ++;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从硬件 FIFO 取出报文
// 参数说明     canfd_n         CANFD 通道
// 返回参数     void            无
// 使用示例     canfd_rx_drain(CANFD_0_CH0);
// 备注信息     内部函数  用户无需关心
//-------------------------------------------------------------------------------------------------------------------
static void canfd_rx_drain (can_index_enum canfd_n)
{
    volatile stc_CANFD_CH_t *ch;
    cy_stc_canfd_rx_buffer_t *rx_buffer;
    can_frame_struct msg;
    uint32 address;
    uint32 index;
    uint32 timeout;
    uint8 byte_index;
    uint8 data_len;
    uint8 guard;

    ch = canfd_ch[canfd_n];

    guard = 0;

    while((ch->M_TTCAN.unRXF0S.stcField.u7F0FL != 0) && (guard < (CANFD_RX_FIFO_NUM + 1)))
    {
        guard ++;

        index = ch->M_TTCAN.unRXF0S.stcField.u6F0GI;

        address = ((uint32) ch & 0xFFFF0000ul) + (uint32) CY_CANFD_MSGRAM_START;

        address += ((uint32) ch->M_TTCAN.unRXF0C.stcField.u14F0SA << 2);

        address += index * CANFD_RX_ELEMENT_WORD * 4u;

        rx_buffer = (cy_stc_canfd_rx_buffer_t *) address;

        memset(&msg, 0, sizeof(can_frame_struct));

        if(rx_buffer->r0_f.xtd == 0)
        {
            msg.id = (uint32)(rx_buffer->r0_f.id >> 18);                        // 标准帧 ID 存放在高 11 位
        }
        else
        {
            msg.id = (uint32) rx_buffer->r0_f.id;
        }

        data_len = canfd_dlc_to_len((uint8) rx_buffer->r1_f.dlc);

        msg.len = (uint16) data_len;                                            // 记录本帧实际数据长度

        for(byte_index = 0; byte_index < data_len; byte_index ++)
        {
            msg.data[byte_index] = (uint8)((rx_buffer->data_area_f[byte_index / 4u] >> ((byte_index % 4u) * 8u)) & 0xFFu);
        }

        canfd_rx_push(canfd_n, &msg);

        ch->M_TTCAN.unRXF0A.u32Register = index;                                // 确认本帧  FIFO 释放该元素

        timeout = 0;

        while((ch->M_TTCAN.unRXF0S.stcField.u6F0GI == index) && (timeout < 1000))
        {
            timeout ++;                                                         // 等待确认生效  避免马上重读同一元素
        }

        if(timeout >= 1000)
        {
            break;                                                              // 确认没有生效  不再重复取同一帧
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取引脚对应的端口和复用功能
// 参数说明     config_struct   引脚配置输出
// 参数说明     tx_pin          发送引脚
// 参数说明     rx_pin          接收引脚
// 返回参数     void            无
// 使用示例     canfd_get_pin_config(&pin_config, tx_pin, rx_pin);
// 备注信息     内部函数  用户无需关心
//-------------------------------------------------------------------------------------------------------------------
static void canfd_get_pin_config (canfd_pin_config_struct *config_struct, can_tx_pin_enum tx_pin, can_rx_pin_enum rx_pin)
{
    switch(tx_pin)
    {
        case CANFD0_CH0_TX_P02_0:
            {
                config_struct->tx_port = GPIO_PRT2;
                config_struct->tx_pin = 0;
                config_struct->tx_hsiom = P2_0_CANFD0_TTCAN_TX0;
                config_struct->tx_channel = CANFD_0_CH0;
            }
            break;
        case CANFD0_CH0_TX_P08_0:
            {
                config_struct->tx_port = GPIO_PRT8;
                config_struct->tx_pin = 0;
                config_struct->tx_hsiom = P8_0_CANFD0_TTCAN_TX0;
                config_struct->tx_channel = CANFD_0_CH0;
            }
            break;
        case CANFD0_CH1_TX_P00_2:
            {
                config_struct->tx_port = GPIO_PRT0;
                config_struct->tx_pin = 2;
                config_struct->tx_hsiom = P0_2_CANFD0_TTCAN_TX1;
                config_struct->tx_channel = CANFD_0_CH1;
            }
            break;
        case CANFD0_CH2_TX_P06_2:
            {
                config_struct->tx_port = GPIO_PRT6;
                config_struct->tx_pin = 2;
                config_struct->tx_hsiom = P6_2_CANFD0_TTCAN_TX2;
                config_struct->tx_channel = CANFD_0_CH2;
            }
            break;
        case CANFD0_CH2_TX_P12_0:
            {
                config_struct->tx_port = GPIO_PRT12;
                config_struct->tx_pin = 0;
                config_struct->tx_hsiom = P12_0_CANFD0_TTCAN_TX2;
                config_struct->tx_channel = CANFD_0_CH2;
            }
            break;
        case CANFD0_CH3_TX_P03_0:
            {
                config_struct->tx_port = GPIO_PRT3;
                config_struct->tx_pin = 0;
                config_struct->tx_hsiom = P3_0_CANFD0_TTCAN_TX3;
                config_struct->tx_channel = CANFD_0_CH3;
            }
            break;
        case CANFD1_CH0_TX_P14_0:
            {
                config_struct->tx_port = GPIO_PRT14;
                config_struct->tx_pin = 0;
                config_struct->tx_hsiom = P14_0_CANFD1_TTCAN_TX0;
                config_struct->tx_channel = CANFD_1_CH0;
            }
            break;
        case CANFD1_CH0_TX_P23_0:
            {
                config_struct->tx_port = GPIO_PRT23;
                config_struct->tx_pin = 0;
                config_struct->tx_hsiom = P23_0_CANFD1_TTCAN_TX0;
                config_struct->tx_channel = CANFD_1_CH0;
            }
            break;
        case CANFD1_CH1_TX_P12_4:
            {
                config_struct->tx_port = GPIO_PRT12;
                config_struct->tx_pin = 4;
                config_struct->tx_hsiom = P12_4_CANFD1_TTCAN_TX1;
                config_struct->tx_channel = CANFD_1_CH1;
            }
            break;
        case CANFD1_CH1_TX_P17_0:
            {
                config_struct->tx_port = GPIO_PRT17;
                config_struct->tx_pin = 0;
                config_struct->tx_hsiom = P17_0_CANFD1_TTCAN_TX1;
                config_struct->tx_channel = CANFD_1_CH1;
            }
            break;
        case CANFD1_CH2_TX_P18_6:
            {
                config_struct->tx_port = GPIO_PRT18;
                config_struct->tx_pin = 6;
                config_struct->tx_hsiom = P18_6_CANFD1_TTCAN_TX2;
                config_struct->tx_channel = CANFD_1_CH2;
            }
            break;
        case CANFD1_CH3_TX_P15_0:
            {
                config_struct->tx_port = GPIO_PRT15;
                config_struct->tx_pin = 0;
                config_struct->tx_hsiom = P15_0_CANFD1_TTCAN_TX3;
                config_struct->tx_channel = CANFD_1_CH3;
            }
            break;
        case CANFD1_CH3_TX_P19_0:
            {
                config_struct->tx_port = GPIO_PRT19;
                config_struct->tx_pin = 0;
                config_struct->tx_hsiom = P19_0_CANFD1_TTCAN_TX3;
                config_struct->tx_channel = CANFD_1_CH3;
            }
            break;
        default:
            {
                zf_assert(0);
            }
            break;
    }

    switch(rx_pin)
    {
        case CANFD0_CH0_RX_P02_1:
            {
                config_struct->rx_port = GPIO_PRT2;
                config_struct->rx_pin = 1;
                config_struct->rx_hsiom = P2_1_CANFD0_TTCAN_RX0;
                config_struct->rx_channel = CANFD_0_CH0;
            }
            break;
        case CANFD0_CH0_RX_P08_1:
            {
                config_struct->rx_port = GPIO_PRT8;
                config_struct->rx_pin = 1;
                config_struct->rx_hsiom = P8_1_CANFD0_TTCAN_RX0;
                config_struct->rx_channel = CANFD_0_CH0;
            }
            break;
        case CANFD0_CH1_RX_P00_3:
            {
                config_struct->rx_port = GPIO_PRT0;
                config_struct->rx_pin = 3;
                config_struct->rx_hsiom = P0_3_CANFD0_TTCAN_RX1;
                config_struct->rx_channel = CANFD_0_CH1;
            }
            break;
        case CANFD0_CH2_RX_P06_3:
            {
                config_struct->rx_port = GPIO_PRT6;
                config_struct->rx_pin = 3;
                config_struct->rx_hsiom = P6_3_CANFD0_TTCAN_RX2;
                config_struct->rx_channel = CANFD_0_CH2;
            }
            break;
        case CANFD0_CH2_RX_P12_1:
            {
                config_struct->rx_port = GPIO_PRT12;
                config_struct->rx_pin = 1;
                config_struct->rx_hsiom = P12_1_CANFD0_TTCAN_RX2;
                config_struct->rx_channel = CANFD_0_CH2;
            }
            break;
        case CANFD0_CH3_RX_P03_1:
            {
                config_struct->rx_port = GPIO_PRT3;
                config_struct->rx_pin = 1;
                config_struct->rx_hsiom = P3_1_CANFD0_TTCAN_RX3;
                config_struct->rx_channel = CANFD_0_CH3;
            }
            break;
        case CANFD1_CH0_RX_P14_1:
            {
                config_struct->rx_port = GPIO_PRT14;
                config_struct->rx_pin = 1;
                config_struct->rx_hsiom = P14_1_CANFD1_TTCAN_RX0;
                config_struct->rx_channel = CANFD_1_CH0;
            }
            break;
        case CANFD1_CH0_RX_P23_1:
            {
                config_struct->rx_port = GPIO_PRT23;
                config_struct->rx_pin = 1;
                config_struct->rx_hsiom = P23_1_CANFD1_TTCAN_RX0;
                config_struct->rx_channel = CANFD_1_CH0;
            }
            break;
        case CANFD1_CH1_RX_P12_5:
            {
                config_struct->rx_port = GPIO_PRT12;
                config_struct->rx_pin = 5;
                config_struct->rx_hsiom = P12_5_CANFD1_TTCAN_RX1;
                config_struct->rx_channel = CANFD_1_CH1;
            }
            break;
        case CANFD1_CH1_RX_P17_1:
            {
                config_struct->rx_port = GPIO_PRT17;
                config_struct->rx_pin = 1;
                config_struct->rx_hsiom = P17_1_CANFD1_TTCAN_RX1;
                config_struct->rx_channel = CANFD_1_CH1;
            }
            break;
        case CANFD1_CH2_RX_P18_7:
            {
                config_struct->rx_port = GPIO_PRT18;
                config_struct->rx_pin = 7;
                config_struct->rx_hsiom = P18_7_CANFD1_TTCAN_RX2;
                config_struct->rx_channel = CANFD_1_CH2;
            }
            break;
        case CANFD1_CH3_RX_P15_1:
            {
                config_struct->rx_port = GPIO_PRT15;
                config_struct->rx_pin = 1;
                config_struct->rx_hsiom = P15_1_CANFD1_TTCAN_RX3;
                config_struct->rx_channel = CANFD_1_CH3;
            }
            break;
        case CANFD1_CH3_RX_P19_1:
            {
                config_struct->rx_port = GPIO_PRT19;
                config_struct->rx_pin = 1;
                config_struct->rx_hsiom = P19_1_CANFD1_TTCAN_RX3;
                config_struct->rx_channel = CANFD_1_CH3;
            }
            break;
        default:
            {
                zf_assert(0);
            }
            break;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CANFD 中断预处理
// 参数说明     canfd_n         CANFD 通道
// 返回参数     uint8           1 接收中断  0 发送中断或无接收
// 使用示例     canfd_isr_handler(CANFD_0_CH0);
// 备注信息     在对应通道的中断服务函数里调用  用于取出 FIFO 并清标志
//-------------------------------------------------------------------------------------------------------------------
uint8 canfd_isr_handler (can_index_enum canfd_n)
{
    volatile stc_CANFD_CH_t *ch;
    uint32 flag;
    uint8 isr_type;

    ch = canfd_ch[canfd_n];

    flag = ch->M_TTCAN.unIR.u32Register;

    isr_type = 0;

    if((flag & CANFD_CH_M_TTCAN_IR_RF0N_Msk) != 0)                              // 接收 FIFO 有新报文
    {
        ch->M_TTCAN.unIR.u32Register = CANFD_CH_M_TTCAN_IR_RF0N_Msk;            // 先写 1 清除接收标志

        canfd_rx_drain(canfd_n);

        isr_type = 1;
    }

    if((flag & CANFD_CH_M_TTCAN_IR_TC_Msk) != 0)                                // 发送完成
    {
        ch->M_TTCAN.unIR.u32Register = CANFD_CH_M_TTCAN_IR_TC_Msk;
    }

    return isr_type;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送一帧 CAN 或 CAN FD 数据帧
// 参数说明     canfd_n         CANFD 通道
// 参数说明     *frame          需要发送的帧缓冲指针
// 参数说明     is_fd           1-CAN FD 数据帧  0-经典 CAN 数据帧
// 返回参数     uint8           ZF_FAIL-失败 ZF_SUCCESS-成功
// 使用示例     canfd_write_frame_internal(CANFD_0_CH0, &frame, 1);
// 备注信息     内部函数  由 can_write_frame 调用
//             数据帧、不切换波特率  帧格式由 canfd_mode_set 设置，默认扩展帧
//             超时时间由 can_set_timeout_ms 设置  默认 1000 ms  等待发送缓冲 0 空闲
//             经典 CAN 长度 0~8 字节  CAN FD 长度 0~64 字节
//-------------------------------------------------------------------------------------------------------------------
static uint8 canfd_write_frame_internal (can_index_enum canfd_n, const can_frame_struct *frame, uint8 is_fd)
{
    volatile stc_CANFD_CH_t *ch;
    cy_stc_canfd_tx_buffer_t *tx_buffer;
    uint32 address;
    uint32 wait_ms;
    canfd_mode_enum mode;
    uint8 dlc;
    uint8 index;

    if((frame == 0) || ((uint32)canfd_n >= CANFD_CHANNEL_NUM))
    {
        zf_assert(0);

        return ZF_FAIL;
    }

    mode = canfd_mode[canfd_n];

    if(frame->len > ((is_fd != 0u) ? CANFD_DATA_LENGTH_MAX : 8u))               // 检查单帧字节数  经典 CAN 最多 8 字节
    {
        zf_assert(0);

        return ZF_FAIL;
    }

    if(mode == CANFD_MODE_STANDARD)
    {
        if(frame->id > 0x7FFu)
        {
            zf_assert(0);

            return ZF_FAIL;
        }
    }
    else
    {
        if(frame->id > 0x1FFFFFFFu)
        {
            zf_assert(0);

            return ZF_FAIL;
        }
    }

    if(is_fd != 0u)                                                             // 根据帧类型计算 DLC
    {
        dlc = canfd_len_to_dlc((uint8) frame->len);                             // CAN FD 按 FD 规则编码长度
    }
    else
    {
        dlc = (uint8) frame->len;                                               // 经典 CAN 的 DLC 就是数据字节数 0~8
    }

    if(dlc > 15u)                                                               // DLC 编码异常
    {
        zf_assert(0);

        return ZF_FAIL;
    }

    if(canfd_ready[canfd_n] == 0)
    {
        zf_assert(0);                                                           // 通道尚未初始化

        return ZF_FAIL;
    }

    ch = canfd_ch[canfd_n];

    if(ch->M_TTCAN.unPSR.stcField.u1BO != 0)
    {
        return ZF_FAIL;
    }

    wait_ms = can_timeout_ms[canfd_n];

    while((ch->M_TTCAN.unTXBRP.u32Register & 0x01ul) != 0)                      // 等待发送缓冲 0 空闲
    {
        if(ch->M_TTCAN.unPSR.stcField.u1BO != 0)
        {
            return ZF_FAIL;
        }

        if(wait_ms == 0)
        {
            return ZF_FAIL;
        }

        wait_ms --;

        system_delay_ms(1u);                                                   // 按毫秒等待发送缓冲空闲
    }

    address = ((uint32) ch & 0xFFFF0000ul) + (uint32) CY_CANFD_MSGRAM_START;

    address += ((uint32) ch->M_TTCAN.unTXBC.stcField.u14TBSA << 2);             // 发送缓冲 0

    tx_buffer = (cy_stc_canfd_tx_buffer_t *) address;
    * ((volatile uint32 *) tx_buffer) = 0;
    * ((volatile uint32 *) tx_buffer + 1) = 0;

    if(mode == CANFD_MODE_STANDARD)
    {
        tx_buffer->t0_f.id = frame->id << 18;                                   // 标准帧 ID 存放在高 11 位
    }
    else
    {
        tx_buffer->t0_f.id = frame->id;
    }

    tx_buffer->t0_f.rtr = 0;                                                    // 数据帧

    if(mode == CANFD_MODE_STANDARD)
    {
        tx_buffer->t0_f.xtd = 0;                                                // 标准帧
    }
    else
    {
        tx_buffer->t0_f.xtd = 1;                                                // 扩展帧
    }

    tx_buffer->t0_f.esi = 0;

    tx_buffer->t1_f.dlc = dlc;

    tx_buffer->t1_f.brs = 0;                                                    // 不切换波特率

    tx_buffer->t1_f.fdf = is_fd;                                                // is_fd 为 1 发送 CAN FD 帧  为 0 发送经典 CAN 帧

    tx_buffer->t1_f.efc = 0;

    tx_buffer->t1_f.mm = 0;

    for(index = 0; index < 16; index ++)
    {
        tx_buffer->data_area_f[index] = 0;                                      // 先清空 64 字节数据区
    }

    for(index = 0; index < frame->len; index ++)
    {
        tx_buffer->data_area_f[index / 4u] |= ((uint32) frame->data[index]) << ((index % 4u) * 8u);
    }

    ch->M_TTCAN.unTXBAR.u32Register = 0x01ul;                                   // 请求发送缓冲 0

    return ZF_SUCCESS;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送一帧 CAN 数据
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
uint8 can_write_frame (can_index_enum canfd_n, const can_frame_struct *frame)
{
    uint8 is_fd = 0;

    if((uint32)canfd_n < CANFD_CHANNEL_NUM)
    {
        is_fd = (canfd_protocol[canfd_n] == CANFD_PROTOCOL_FD) ? 1u : 0u;       // 按通道当前协议模式选择帧类型
    }

    return canfd_write_frame_internal(canfd_n, frame, is_fd);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询读一个帧
// 参数说明     canfd_n         CANFD 通道
// 参数说明     *frame          读出指针
// 返回参数     uint8           ZF_FAIL-失败 ZF_SUCCESS-成功
// 使用示例     can_query_frame(CANFD_0_CH0, &frame);
// 备注信息     会先把硬件 FIFO 中的报文搬进软件缓冲区  短帧后面补 0
//-------------------------------------------------------------------------------------------------------------------
uint8 can_query_frame (can_index_enum canfd_n, can_frame_struct *frame)
{
    canfd_rx_ring_struct *ring;
    uint32 primask;
    uint8 result;

    result = ZF_FAIL;

    if( ((frame == 0) || ((uint32)canfd_n >= CANFD_CHANNEL_NUM))
    ||  (canfd_ready[canfd_n] == 0))
    {
        zf_assert(0);

        return result;
    }

    primask = __get_PRIMASK();

    __disable_irq();

    canfd_rx_drain(canfd_n);

    ring = &canfd_rx_ring[canfd_n];

    if(ring->count != 0)
    {
        *frame = ring->msg[ring->tail];

        ring->tail ++;

        if(ring->tail >= CANFD_RX_BUFFER_SIZE)
        {
            ring->tail = 0;
        }

        ring->count --;

        result = ZF_SUCCESS;
    }

    __set_PRIMASK(primask);

    return result;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     阻塞读一个帧
// 参数说明     canfd_n         CANFD 通道
// 参数说明     *frame          读出指针
// 返回参数     uint8           ZF_FAIL-失败 ZF_SUCCESS-成功
// 使用示例     can_read_frame(CANFD_0_CH0, &frame);
// 备注信息     无数据时一直等待  直到收到一帧
//-------------------------------------------------------------------------------------------------------------------
uint8 can_read_frame (can_index_enum canfd_n, can_frame_struct *frame)
{
    if( ((frame == 0) || ((uint32)canfd_n >= CANFD_CHANNEL_NUM))
    ||  (canfd_ready[canfd_n] == 0))
    {
        zf_assert(0);

        return ZF_FAIL;
    }

    while(can_query_frame(canfd_n, frame) != ZF_SUCCESS)
    {
    }

    return ZF_SUCCESS;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取 CAN 中断标志和节点错误状态
// 参数说明     canfd_n         CANFD 通道
// 返回参数     uint32          IR 中断标志与 CAN_FLAG_NODE_* 状态
// 使用示例     uint32 flag = can_flag_get(CANFD_0_CH0);
// 备注信息     CAN_FLAG_NODE_* 反映当前节点状态
//-------------------------------------------------------------------------------------------------------------------
uint32 can_flag_get (can_index_enum canfd_n)
{
    volatile stc_CANFD_CH_t *ch;
    uint32 result;

    result = 0;

    if( ((uint32)canfd_n >= CANFD_CHANNEL_NUM)
    ||  (canfd_ready[canfd_n] == 0))
    {
        return result;
    }

    ch = canfd_ch[canfd_n];

    result = ch->M_TTCAN.unIR.u32Register & CAN_FLAG_IR_MASK;

    if(ch->M_TTCAN.unPSR.stcField.u1EW != 0)
    {
        result |= CAN_FLAG_NODE_WARNING;
    }

    if(ch->M_TTCAN.unPSR.stcField.u1EP != 0)
    {
        result |= CAN_FLAG_NODE_ERROR_PASSIVE;
    }

    if(ch->M_TTCAN.unPSR.stcField.u1BO != 0)
    {
        result |= CAN_FLAG_NODE_BUS_OFF;
    }

    return result;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清除 CAN 中断标志和节点错误状态
// 参数说明     canfd_n         CANFD 通道
// 参数说明     status          需要清除的标志
// 返回参数     void            无
// 使用示例     can_flag_clear(CANFD_0_CH0, CAN_FLAG_NODE_BUS_OFF);
// 备注信息     清除总线关闭时取消未完成发送并请求恢复节点
//             错误被动和警告随错误计数变化，成功收发后由硬件退出
//-------------------------------------------------------------------------------------------------------------------
void can_flag_clear (can_index_enum canfd_n, uint32 status)
{
    volatile stc_CANFD_CH_t *ch;
    uint32 ir_status;
    uint32 timeout;

    if( ((uint32)canfd_n >= CANFD_CHANNEL_NUM)
    ||  (canfd_ready[canfd_n] == 0))
    {
        return;
    }

    ch = canfd_ch[canfd_n];

    ir_status = status & CAN_FLAG_IR_MASK;

    if( (0u != (status & (CAN_FLAG_NODE_BUS_OFF | CAN_FLAG_BUS_OFF)))
    &&  ((0u != ch->M_TTCAN.unPSR.stcField.u1BO) || (0u != ch->M_TTCAN.unCCCR.stcField.u1INIT)))
    {
        if(0u != (ch->M_TTCAN.unTXBRP.u32Register & 0x01ul))
        {
            ch->M_TTCAN.unTXBCR.u32Register = 0x01ul;                           // 取消发送缓冲 0 里未完成的报文
        }

        ir_status |= CAN_FLAG_BUS_OFF;
        ir_status |= CAN_FLAG_ERROR_PASSIVE;
        ir_status |= CAN_FLAG_WARNING;
        ir_status |= CAN_FLAG_PROTOCOL_ARB;
        ir_status |= CAN_FLAG_PROTOCOL_DATA;
        ir_status |= CAN_FLAG_TX_CANCEL;

        ch->M_TTCAN.unCCCR.stcField.u1CCE = 0;

        timeout = 1000000;

        while((ch->M_TTCAN.unCCCR.stcField.u1CCE != 0) && (timeout != 0))
        {
            timeout --;
        }

        ch->M_TTCAN.unCCCR.stcField.u1INIT = 0;                                 // 请求退出初始化状态  等待总线恢复
    }

    if( (0u != (status & (CAN_FLAG_PROTOCOL_ARB | CAN_FLAG_PROTOCOL_DATA)))
    &&  (0u == ch->M_TTCAN.unPSR.stcField.u1BO)
    &&  (0u == ch->M_TTCAN.unCCCR.stcField.u1INIT)
    &&  (0u != (ch->M_TTCAN.unTXBRP.u32Register & 0x01ul)))
    {
        ch->M_TTCAN.unTXBCR.u32Register = 0x01ul;
        ir_status |= CAN_FLAG_TX_CANCEL;
    }

    if(ir_status != 0)
    {
        ch->M_TTCAN.unIR.u32Register = ir_status;                               // 写 1 清除对应中断标志
    }
}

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
//             标准帧过滤也可使用此接口  或使用对齐接口 can_set_filter
//             第一次调用会关闭上电默认的全接收  配置期间通道会短暂退出总线
//-------------------------------------------------------------------------------------------------------------------
void canfd_set_filter (can_index_enum canfd_n, uint8 filter_n, uint32 id, uint32 mask, uint8 ide)
{
    volatile stc_CANFD_CH_t *ch;

    if((uint32)canfd_n >= CANFD_CHANNEL_NUM)
    {
        zf_assert(0);

        return;
    }

    if(ide == 0)
    {
        if(filter_n >= CANFD_STD_FILTER_NUM)
        {
            zf_assert(0);

            return;
        }

        id &= 0x7FFu;

        mask &= 0x7FFu;
    }
    else if(ide == 1)
    {
        if(filter_n >= CANFD_EXT_FILTER_NUM)
        {
            zf_assert(0);

            return;
        }

        id &= 0x1FFFFFFFu;

        mask &= 0x1FFFFFFFu;
    }
    else
    {
        zf_assert(0);

        return;
    }

    ch = canfd_ch[canfd_n];

    if(canfd_config_lock(ch) == 0)
    {
        zf_assert(0);

        return;
    }

    if(canfd_accept_all[canfd_n] != 0)
    {
        canfd_filter_clear(ch);                                                 // 去掉全接收  避免新滤波器被范围滤波覆盖

        canfd_accept_all[canfd_n] = 0;
    }

    canfd_filter_write(ch, filter_n, id, mask, ide);

    canfd_config_unlock(ch);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN 配置标准帧过滤器（对齐接口）
// 参数说明     canfd_n         CANFD 通道
// 参数说明     filter_index    过滤器索引  0~15
// 参数说明     filter_id       过滤器 ID  11 位
// 参数说明     filter_mask     过滤器掩码  11 位
// 返回参数     void            无
// 使用示例     can_set_filter(CANFD_0_CH0, 0, 0x123, 0x7FF);
// 备注信息     仅配置标准帧  与 TC4D7 示例接口对齐
//             等价于 canfd_set_filter(canfd_n, filter_index, filter_id, filter_mask, 0)
//             调用后未匹配的标准帧不再接收
//-------------------------------------------------------------------------------------------------------------------
void can_set_filter (can_index_enum canfd_n, uint32 filter_index, uint32 filter_id, uint32 filter_mask)
{
    if(filter_index >= CANFD_STD_FILTER_NUM)
    {
        zf_assert(0);

        return;
    }

    canfd_set_filter(canfd_n, (uint8) filter_index, filter_id, filter_mask, 0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     恢复为接收全部 ID
// 参数说明     canfd_n         CANFD 通道
// 返回参数     void            无
// 使用示例     canfd_filter_accept_all(CANFD_0_CH0);
// 备注信息     标准帧和扩展帧都会接收  配置期间通道会短暂退出总线
//-------------------------------------------------------------------------------------------------------------------
void canfd_filter_accept_all (can_index_enum canfd_n)
{
    volatile stc_CANFD_CH_t *ch;

    if((uint32)canfd_n >= CANFD_CHANNEL_NUM)
    {
        zf_assert(0);

        return;
    }

    ch = canfd_ch[canfd_n];

    if(canfd_config_lock(ch) == 0)
    {
        zf_assert(0);

        return;
    }

    canfd_filter_write_accept_all(ch);

    canfd_accept_all[canfd_n] = 1;

    canfd_config_unlock(ch);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送完成中断开关
// 参数说明     canfd_n         CANFD 通道
// 参数说明     status          0-关 1-开
// 返回参数     void            无
// 使用示例     can_tx_interrupt(CANFD_0_CH0, 1);
// 备注信息     中断函数里需要调用 canfd_isr_handler
//-------------------------------------------------------------------------------------------------------------------
void can_tx_interrupt (can_index_enum canfd_n, uint32 status)
{
    if((uint32)canfd_n >= CANFD_CHANNEL_NUM)
    {
        return;
    }

    if(status)
    {
        canfd_ch[canfd_n]->M_TTCAN.unIE.stcField.u1TCE = 1;
        canfd_ch[canfd_n]->M_TTCAN.unTXBTIE.u32Register |= 0x01ul;               // 使能发送缓冲 0 的发送完成中断
    }
    else
    {
        canfd_ch[canfd_n]->M_TTCAN.unIE.stcField.u1TCE = 0;
        canfd_ch[canfd_n]->M_TTCAN.unTXBTIE.u32Register &= ~0x01ul;              // 关闭发送缓冲 0 的发送完成中断
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     接收中断开关
// 参数说明     canfd_n         CANFD 通道
// 参数说明     status          0-关 1-开
// 返回参数     void            无
// 使用示例     can_rx_interrupt(CANFD_0_CH0, 1);
// 备注信息     初始化默认打开  关闭后仍可用 can_read_frame 查询硬件 FIFO
//-------------------------------------------------------------------------------------------------------------------
void can_rx_interrupt (can_index_enum canfd_n, uint32 status)
{
    if((uint32)canfd_n >= CANFD_CHANNEL_NUM)
    {
        return;
    }

    if(status)
    {
        canfd_ch[canfd_n]->M_TTCAN.unIE.stcField.u1RF0NE = 1;
    }
    else
    {
        canfd_ch[canfd_n]->M_TTCAN.unIE.stcField.u1RF0NE = 0;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     查询通道是否处于总线关闭
// 参数说明     canfd_n         CANFD 通道
// 返回参数     uint8           1 总线关闭  0 未关闭
// 使用示例     canfd_bus_off_check(CANFD_0_CH0);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint8 canfd_bus_off_check (can_index_enum canfd_n)
{
    return(uint8) canfd_ch[canfd_n]->M_TTCAN.unPSR.stcField.u1BO;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     请求从总线关闭状态恢复
// 参数说明     canfd_n         CANFD 通道
// 返回参数     void            无
// 使用示例     canfd_bus_off_recover(CANFD_0_CH0);
// 备注信息     仅在总线关闭时清除 INIT  恢复还需要总线上出现足够的隐性位
//-------------------------------------------------------------------------------------------------------------------
void canfd_bus_off_recover (can_index_enum canfd_n)
{
    volatile stc_CANFD_CH_t *ch;
    uint32 timeout;

    ch = canfd_ch[canfd_n];

    if(ch->M_TTCAN.unPSR.stcField.u1BO == 0)
    {
        return;
    }

    timeout = 1000000;

    ch->M_TTCAN.unCCCR.stcField.u1INIT = 0;

    while((ch->M_TTCAN.unCCCR.stcField.u1INIT != 0) && (timeout != 0))
    {
        timeout --;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置 CANFD 发送帧模式
// 参数说明     canfd_n         CANFD 通道
// 参数说明     mode            帧模式  见 canfd_mode_enum
// 返回参数     void            无
// 使用示例     canfd_mode_set(CANFD_0_CH0, CANFD_MODE_STANDARD);
// 备注信息     默认扩展帧  CANFD 协议保持不变  仅切换标准帧/扩展帧格式
//-------------------------------------------------------------------------------------------------------------------
void canfd_mode_set (can_index_enum canfd_n, canfd_mode_enum mode)
{
    if((uint32)canfd_n >= CANFD_CHANNEL_NUM)
    {
        zf_assert(0);

        return;
    }

    if( (mode != CANFD_MODE_STANDARD)
    &&  (mode != CANFD_MODE_EXTENDED))
    {
        zf_assert(0);

        return;
    }

    canfd_mode[canfd_n] = mode;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN 设置发送超时时间
// 参数说明     canfd_n         CANFD 通道
// 参数说明     timeout_ms      超时时间  单位 ms
// 返回参数     void            无
// 使用示例     can_set_timeout_ms(CANFD_0_CH0, 1000);
// 备注信息     只作用于 can_write_frame  等待发送缓冲 0 空闲
//-------------------------------------------------------------------------------------------------------------------
void can_set_timeout_ms (can_index_enum canfd_n, uint32 timeout_ms)
{
    if((uint32)canfd_n < CANFD_CHANNEL_NUM)
    {
        can_timeout_ms[canfd_n] = timeout_ms;
    }
}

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
void can_set_protocol (can_index_enum canfd_n, canfd_protocol_enum protocol)
{
    if((uint32)canfd_n >= CANFD_CHANNEL_NUM)
    {
        zf_assert(0);

        return;
    }

    if( (protocol != CANFD_PROTOCOL_CLASSIC)
    &&  (protocol != CANFD_PROTOCOL_FD))
    {
        zf_assert(0);

        return;
    }

    canfd_protocol[canfd_n] = protocol;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     CAN 初始化
// 参数说明     canfd_n         CANFD 通道
// 参数说明     baud            波特率  单位 baud  支持 125000~8000000
// 参数说明     tx_pin          发送引脚
// 参数说明     rx_pin          接收引脚
// 返回参数     void            无
// 使用示例     can_init(CANFD_0_CH0, 500000, CANFD0_CH0_TX_P02_0, CANFD0_CH0_RX_P02_1);
// 备注信息     各通道共用 80 MHz 内核时钟  默认接收全部标准帧和扩展帧
//             can_init 后默认单速率 CAN FD 模式（FDF=1、BRS=0），默认扩展帧
//             可用 can_set_protocol 切换到经典 CAN 模式  单帧长度由 can_frame_struct.len 决定
//             CAN FD 支持 0~64 字节不定长  经典 CAN 支持 0~8 字节
//-------------------------------------------------------------------------------------------------------------------
void can_init (can_index_enum canfd_n, uint32 baud, can_tx_pin_enum tx_pin, can_rx_pin_enum rx_pin)
{
    canfd_pin_config_struct pin_config = {0};
    cy_stc_gpio_pin_config_t gpio_pin_config = {0};
    cy_stc_canfd_config_t canfd_config;
    cy_stc_sysint_irq_t canfd_irq_cfg;
    uint32 canfd_clock_group;

    if((uint32)canfd_n >= CANFD_CHANNEL_NUM)
    {
        zf_assert(0);

        return;
    }

    can_set_timeout_ms(canfd_n, 1000u);

    canfd_get_pin_config(&pin_config, tx_pin, rx_pin);

    zf_assert(pin_config.tx_channel == canfd_n);

    zf_assert(pin_config.rx_channel == canfd_n);

    if((pin_config.tx_channel != canfd_n) || (pin_config.rx_channel != canfd_n))
    {
        return;
    }

    memset(&canfd_config, 0, sizeof(cy_stc_canfd_config_t));

    if(canfd_calc_bitrate(CANFD_CLOCK_FREQ, (uint32) baud, 0, &canfd_config.bitrate, 0, 0) == 0)
    {
        zf_assert(0);                                                           // 仲裁段波特率无法整除

        return;
    }

    if(canfd_calc_bitrate(CANFD_CLOCK_FREQ, (uint32) baud, 1, &canfd_config.fastBitrate, 0, 0) == 0)
    {
        zf_assert(0);                                                           // 数据段波特率无法整除

        return;
    }

    gpio_pin_config.driveMode = CY_GPIO_DM_HIGHZ;

    gpio_pin_config.hsiom = pin_config.rx_hsiom;

    Cy_GPIO_Pin_Init(pin_config.rx_port, pin_config.rx_pin, &gpio_pin_config);

    gpio_pin_config.driveMode = CY_GPIO_DM_STRONG_IN_OFF;

    gpio_pin_config.hsiom = pin_config.tx_hsiom;

    Cy_GPIO_Pin_Init(pin_config.tx_port, pin_config.tx_pin, &gpio_pin_config);

    canfd_clock_group = (uint32) Cy_SysClk_GetClockGroup(canfd_pclk[canfd_n]);  // CANFD 时钟所在的分频器组

    if(canfd_clock_ready == 0)
    {
        Cy_SysClk_PeriphSetDivider(canfd_clock_group, CY_SYSCLK_DIV_8_BIT, CANFD_DIVIDER_NUM, CANFD_DIVIDER_VALUE);

        Cy_SysClk_PeriphEnableDivider(canfd_clock_group, CY_SYSCLK_DIV_8_BIT, CANFD_DIVIDER_NUM);

        canfd_clock_ready = 1;                                                  // 80 MHz 分频器只配置一次
    }

    Cy_SysClk_PeriphAssignDivider(canfd_pclk[canfd_n], CY_SYSCLK_DIV_8_BIT, CANFD_DIVIDER_NUM);

    canfd_config.canFDMode = true;                                              // 打开 CAN FD 模式

    canfd_config.tdcConfig.tdcEnabled = false;                                  // 关闭发送延迟补偿

    canfd_config.tdcConfig.tdcOffset = 0;                                       // 补偿偏移量保持 0

    canfd_config.tdcConfig.tdcFilterWindow = 0;                                 // 补偿滤波窗口保持 0

    canfd_config.sidFilterConfig.numberOfSIDFilters = CANFD_STD_FILTER_NUM;     // 标准帧滤波器个数

    canfd_config.sidFilterConfig.sidFilter = canfd_sid_filter_init;             // 标准帧滤波表  0 号接收全部标准帧

    canfd_config.extidFilterConfig.numberOfEXTIDFilters = CANFD_EXT_FILTER_NUM; // 扩展帧滤波器个数

    canfd_config.extidFilterConfig.extidFilter = canfd_ext_filter_init;         // 扩展帧滤波表  0 号接收全部扩展帧

    canfd_config.extidFilterConfig.extIDANDMask = 0x1FFFFFFFul;                 // 29 位扩展 ID 全部参与比较

    canfd_config.globalFilterConfig.nonMatchingFramesStandard = CY_CANFD_REJECT_NON_MATCHING; // 不匹配的标准帧丢弃

    canfd_config.globalFilterConfig.nonMatchingFramesExtended = CY_CANFD_REJECT_NON_MATCHING; // 不匹配的扩展帧丢弃

    canfd_config.globalFilterConfig.rejectRemoteFramesStandard = false;         // 允许标准远程帧进入滤波

    canfd_config.globalFilterConfig.rejectRemoteFramesExtended = false;         // 允许扩展远程帧进入滤波

    canfd_config.rxBufferDataSize = CY_CANFD_BUFFER_DATA_SIZE_64;               // 专用接收缓冲数据区 64 字节

    canfd_config.rxFifo1DataSize = CY_CANFD_BUFFER_DATA_SIZE_64;                // 接收 FIFO1 数据区 64 字节

    canfd_config.rxFifo0DataSize = CY_CANFD_BUFFER_DATA_SIZE_64;                // 接收 FIFO0 数据区 64 字节

    canfd_config.txBufferDataSize = CY_CANFD_BUFFER_DATA_SIZE_64;               // 发送缓冲数据区 64 字节

    canfd_config.rxFifo0Config.mode = CY_CANFD_FIFO_MODE_BLOCKING;              // FIFO0 满后不再写入新帧

    canfd_config.rxFifo0Config.watermark = 0;                                   // FIFO0 水位设为 0

    canfd_config.rxFifo0Config.numberOfFifoElements = CANFD_RX_FIFO_NUM;        // FIFO0 深度

    canfd_config.rxFifo0Config.topPointerLogicEnabled = false;                  // FIFO0 按普通读指针取数

    canfd_config.noOfRxBuffers = 0;                                             // 不分配专用接收缓冲

    canfd_config.noOfTxBuffers = 1;                                             // 发送缓冲只用 0 号

    if(Cy_CANFD_Init(canfd_ch[canfd_n], &canfd_config) != CY_CANFD_SUCCESS)
    {
        zf_assert(0);

        return;
    }

    canfd_protocol[canfd_n] = CANFD_PROTOCOL_FD;                                // can_init 后默认 CAN FD 模式

    memset(&canfd_rx_ring[canfd_n], 0, sizeof(canfd_rx_ring_struct));

    canfd_accept_all[canfd_n] = 1;

    canfd_ready[canfd_n] = 1;

    can_rx_interrupt(canfd_n, 1);

    can_tx_interrupt(canfd_n, 0);

    canfd_irq_cfg.sysIntSrc = canfd_irqn[canfd_n];

    canfd_irq_cfg.intIdx = CANFD_USE_ISR;

    canfd_irq_cfg.isEnabled = true;

    interrupt_init(&canfd_irq_cfg, canfd_isr_func[canfd_n], 3);
}

