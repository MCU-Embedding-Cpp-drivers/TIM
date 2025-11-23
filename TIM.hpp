#ifndef __TIM_H
#define __TIM_H

#include "System.hpp"
#include "SystemTypes.hpp"

#include "stm32g4xx_hal_tim.h"

// 定时器类
class TIM
{
  public:
	/**
	 * 计数模式
	 */
	enum class Counter_Mode {
		UP = 0, // 向上计数模式
		DOWN,	// 向下计数模式

		// 以下为居中对齐计数模式（部分芯片不支持）
		// 计数器达到自动重载值时不归零而是反向计数直到0，再开始递增
		CENTER_ALIGNED_1, // 先向上计数到ARR，再向下计数到0 //! UEV时间仅在向下计数到0时产生
		CENTER_ALIGNED_2, // 先向下计数到0，再向上计数到ARR //! UEV时间仅在向上计数到ARR时产生
		CENTER_ALIGNED_3, // 计数器在向上计数（0 → ARR）和向下计数（ARR →
						  // 0）之间交替进行。起始方向取决于TIMx_CR1寄存器中的DIR位的初始状态，默认先向上
						  //! 在每一个计数方向的终点都会产生一次更新事件
	};

	/**
	 *  定时器通道标记
	 */
	enum TIM_Channel : uint32_t {
		CH1	   = TIM_CHANNEL_1,
		CH2	   = TIM_CHANNEL_2,
		CH3	   = TIM_CHANNEL_3,
		CH4	   = TIM_CHANNEL_4,
		CH5	   = TIM_CHANNEL_5,
		CH6	   = TIM_CHANNEL_6,
		CH_ALL = TIM_CHANNEL_ALL, // 用于全局操作，如停止所有通道
	};

	/**
	 * @brief 构造函数：绑定已初始化的 TIM_HandleTypeDef 指针
	 * @param htim 指向由 HAL_TIM_Base_Init() 初始化的句柄
	 * @param bus_clock_hz 总线时钟频率（Hz），用于频率计算
	 */
	explicit TIM(TIM_HandleTypeDef* htim, uint32_t bus_clock_hz);

	ErrorCode Init();

	/**
	 * @brief 获取底层 HAL 句柄（供 PWM 或其他模块直接使用）
	 */
	TIM_HandleTypeDef* getHALHandle() {
		return _htim;
	}

	/**
	 * @brief 获取当前总线时钟频率
	 * @return 当前总线时钟频率，若句柄无效返回 0
	 */
	/**
	 * @brief 获取当前总线时钟频率
	 * @return 当前总线时钟频率（Hz）
	 */
	uint32_t getBusClockFrequency() {
		return _bus_clock_frequency;
	}

	/**
	 * @brief 获取定时器预分配系数
	 * @return 预分配系数
	 */
	uint32_t getPrescale() {
		return *_psr_ptr;
	}

	/**
	 * @brief 获取当前自动重装值
	 * @return 当前自动重装值，若句柄无效返回 0
	 */
	uint32_t getARR() {
		return *_arr_ptr;
	}

	/**
	 * @brief 先更新对应通道CCR再返回对应通道CCR
	 * @param channel 要读取的通道
	 * @return 选定通道CCR计数值
	 */
	uint32_t getCCR(TIM_Channel channel);

	/**
	 * @brief 获取CNT计数器
	 * 
	 * @return uint32_t 
	 */
	uint32_t getCNT();

	/**
	 * @brief 获取当前周期（单位：计数脉冲数）
	 * @return 周期 = ARR + 1
	 */
	uint32_t getPeriod();

	/**
	 * @brief 获取当前实际频率（Hz）
	 * @return 频率 = bus_clock / (PSC + 1) / (ARR + 1)
	 */
	uint32_t getRealFrequency();
	
	/**
	 * @brief 获取时钟分频设置（CKD）
	 * @return 分频系数：1/2/4
	 */
	uint32_t getClockDivision();

	/**
	 * @brief 设置预分频系数（Prescaler）
	 * @param prescale 范围 [0, 65535]
	 * @return ErrorCode
	 */
	ErrorCode setPSR(uint16_t prescale);

	/**
	 * @brief 设置自动重载值
	 * @param auto_reload 范围 [0, 65535]
	 * @return ErrorCode
	 */
	ErrorCode setARR(uint32_t auto_reload);

	ErrorCode setCCR(uint32_t ccr, TIM_Channel channel);

	/**
	 * @brief 自动计算并设置定时器频率，返回实际频率与目标频率的绝对误差（Hz）
	 *
	 * 本函数通过枚举所有合法的预分频系数（PSC）和自动重载值（ARR）组合，
	 * 寻找最接近目标频率的配置，并直接写入 TIMx_PSC 和 TIMx_ARR 寄存器。
	 * 无需调用 HAL_TIM_Base_Init，不依赖 Init 结构体，适用于运行时动态调整。
	 *
	 * @param hz 目标频率，单位 Hz （受限于总线时钟）
	 * @return int32_t 实际频率与目标频率的绝对误差（单位：Hz）
	 *         - 0：精确匹配
	 *         - 正值：实际频率高于目标频率
	 *         - 负值：实际频率低于目标频率
	 *         - INT32_MAX：句柄无效或无法在 16 位范围内配置
	 *
	 * @note 1. 仅支持 16 位定时器（PSC ∈ [0, 65535], ARR ∈ [0, 65535]）
	 *       2. 定时器输入时钟需为真实值（含 APB 倍频），需确保构造时传入正确 bus_clock_frequency
	 *       3. 修改寄存器后立即生效，若定时器正在运行，可能导致周期不连续
	 *       4. 建议在调用前停止定时器（stop），修改后再启动（start），以保证波形稳定
	 *       5. 最小可配置周期：PSC=0, ARR=0 → f = f_clock / 1 → 最大频率 = bus_clock
	 *          最大可配置周期：PSC=65535, ARR=65535 → f = f_clock / 65536²
	 */
	ErrorCode setAutoFrequency(float hz);

	/**
	 * @brief 设置计数模式
	 * @param mode 计数模式枚举值
	 * @return ErrorCode
	 *   - OK: 模式设置成功
	 *   - Fail: 句柄无效或模式不支持
	 */
	ErrorCode setCounterMode(Counter_Mode mode);

	/**
	 * @brief 启动定时器（向上计数，无中断）
	 * @return ErrorCode
	 *   - OK: 启动成功
	 *   - Fail: 句柄无效或启动失败
	 */
	ErrorCode start();

	/**
	 * @brief 停止定时器
	 * @return ErrorCode
	 *   - OK: 停止成功
	 *   - Fail: 句柄无效或停止失败
	 */
	ErrorCode stop();

  private:
	TIM_HandleTypeDef* _htim;				 // 持有外部初始化的句柄指针（不拥有）
	uint32_t		   _bus_clock_frequency; // 该定时器的总线时钟频率（Hz）
	volatile uint32_t* _psr_ptr;			 // 预分频系数指针
	volatile uint32_t* _arr_ptr;		 // 自动重装寄存器值(ARR)指针
	volatile uint32_t* _cnt_ptr;	// 计数器指针

	ErrorCode setPSRptr();

	ErrorCode setARRptr();

	ErrorCode setCNTptr();
};

#endif //! __TIM_H
