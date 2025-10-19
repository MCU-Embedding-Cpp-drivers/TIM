#include "TIM.hpp"

#include <cfloat>

TIM::TIM(TIM_HandleTypeDef* htim, uint32_t bus_clock_hz) : _htim(htim), _bus_clock_frequency(bus_clock_hz) {
}

/**
 * @brief 初始化函数，必须在HAL初始化之后调用
 *
 * @return ErrorCode 
 */
ErrorCode TIM::Init() {
	setPSRptr();
	setARRptr();
	setCNTptr();

	return ErrorCode::OK;
}

/**
 * @brief 返回对应通道CCR
 * @param channel 要读取的通道
 * @return 选定通道CCR计数值
 */
uint32_t TIM::getCCR(TIM_Channel channel) {
	switch (channel) {
		case CH1:
			return _htim->Instance->CCR1;
			break;

		case CH2:
			return _htim->Instance->CCR2;
			break;

		case CH3:
			return _htim->Instance->CCR3;
			break;

		case CH4:
			return _htim->Instance->CCR4;
			break;

		case CH5:
			return _htim->Instance->CCR5;
			break;

		case CH6:
			return _htim->Instance->CCR6;
			break;

		default:
			return 0;
	}
}

uint32_t TIM::getCNT() {
	return _htim->Instance->CNT;
}

/**
 * @brief 获取当前周期（单位：计数脉冲数）
 * @return 周期 = ARR + 1
 */
uint32_t TIM::getPeriod() {
	return _htim->Instance->ARR + 1;
}

/**
 * @brief 获取当前实际频率（Hz）
 * @return 频率 = bus_clock / (PSC + 1) / (ARR + 1)
 */
uint32_t TIM::getRealFrequency() {
	uint32_t psc = _htim->Instance->PSC;
	uint32_t arr = _htim->Instance->ARR;
	if (psc == 0 || arr == 0) {
		return 0;
	}

	uint32_t clock = _bus_clock_frequency;

	return clock / (psc + 1) / (arr + 1);
}

ErrorCode TIM::setPSRptr() {
	_psr_ptr = &(_htim->Instance->PSC);
	return ErrorCode::OK;
}

ErrorCode TIM::setARRptr() {
	_arr_ptr = &(_htim->Instance->ARR);
	return ErrorCode::OK;
}

ErrorCode TIM::setCNTptr() {
	_cnt_ptr = &(_htim->Instance->CNT);
	return ErrorCode::OK;
}

/**
 * @brief 设置预分频系数（Prescaler）
 * @param prescale 范围 [0, 65535]
 * @return ErrorCode
 */
inline ErrorCode TIM::setPSR(uint16_t prescale) {
	*_psr_ptr = prescale; // 直接写寄存器
	return ErrorCode::OK;
}

/**
 * @brief 设置自动重载值
 * @param auto_reload 范围 [0, 65535]
 * @return ErrorCode
 */
inline ErrorCode TIM::setARR(uint32_t auto_reload) {
	*_arr_ptr = auto_reload; // 直接写寄存器
	return ErrorCode::OK;
}

ErrorCode TIM::setCCR(uint32_t ccr, TIM_Channel channel) {
	switch (channel) {
		case CH1:
			_htim->Instance->CCR1 = ccr;
			break;

		case CH2:
			_htim->Instance->CCR2 = ccr;
			break;

		case CH3:
			_htim->Instance->CCR3 = ccr;
			break;

		case CH4:
			_htim->Instance->CCR4 = ccr;
			break;

		case CH5:
			_htim->Instance->CCR5 = ccr;
			break;

		case CH6:
			_htim->Instance->CCR6 = ccr;
			break;

		case CH_ALL:
			_htim->Instance->CCR1 = ccr;
			_htim->Instance->CCR2 = ccr;
			_htim->Instance->CCR3 = ccr;
			_htim->Instance->CCR4 = ccr;
			_htim->Instance->CCR5 = ccr;
			_htim->Instance->CCR6 = ccr;
			break;

		default:
			return ErrorCode::InvalidParam;
			break;
	}
	return ErrorCode::OK;
}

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
 *       2. 定时器输入时钟需为真实值（含 APB 倍频），请确保构造时传入正确 bus_clock_frequency
 *       3. 修改寄存器后立即生效，若定时器正在运行，可能导致周期不连续
 *       4. 建议在调用前停止定时器（stop），修改后再启动（start），以保证波形稳定
 *       5. 最小可配置周期：PSC=0, ARR=0 → f = f_clock / 1 → 最大频率 = bus_clock
 *          最大可配置周期：PSC=65535, ARR=65535 → f = f_clock / 65536²
 */
ErrorCode TIM::setAutoFrequency(float hz) {
	if (!_htim || hz <= 0) {
		return ErrorCode::Fail;
	}

	uint32_t clock = _bus_clock_frequency;
	if (clock < SystemCoreClock) {
		clock *= 2;
	}

	float best_error = FLT_MAX;
	uint32_t best_p = 1;
	uint32_t best_period = 1;

	// 增加对小频率的处理
	for (uint32_t p = 1; p <= 65535; ++p) {
		float period_val = (float)clock / (p * hz);

		// 对于低频率的处理，允许period_val小于1
		if (period_val < 1.0f) {
			continue;
		}

		// 保证period_val在16位范围内
		if (period_val < 1.0f || period_val > 65535.0f) {
			continue;
		}

		uint32_t actual_freq = (uint32_t)(clock / (p * period_val));
		float error = (float)actual_freq - hz;

		// 使用绝对误差
		if (error < 0) {
			error = -error;
		}

		if (error < best_error) {
			best_error = error;
			best_p = p;
			best_period = (uint32_t)period_val;

			// 完全匹配则提前退出
			if (error == 0) {
				break;
			}
		}
	}

	// 无法找到合适的配置
	if (best_error == FLT_MAX) {
		return ErrorCode::Fail;
	}

	// 如果频率过低，返回错误
	if (best_period < 1 || best_period > 65535 || best_p < 1 || best_p > 65535) {
		return ErrorCode::InvalidParam;
	}

	_htim->Instance->PSC = best_p - 1;
	_htim->Instance->ARR = best_period - 1;

	return ErrorCode::OK;
}

/**
 * @brief 设置计数模式
 * @param mode 计数模式枚举值
 * @return ErrorCode
 *   - OK: 模式设置成功
 *   - Fail: 句柄无效或模式不支持
 */
ErrorCode TIM::setCounterMode(Counter_Mode mode) {
	if (!_htim) {
		return ErrorCode::Fail;
	}

	// 清除原有模式，避免残留
	_htim->Init.CounterMode = TIM_COUNTERMODE_UP;

	switch (mode) {
		case Counter_Mode::UP:
			_htim->Init.CounterMode = TIM_COUNTERMODE_UP;
			break;
		case Counter_Mode::DOWN:
			_htim->Init.CounterMode = TIM_COUNTERMODE_DOWN;
			break;
		case Counter_Mode::CENTER_ALIGNED_1:
			_htim->Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
			break;
		case Counter_Mode::CENTER_ALIGNED_2:
			_htim->Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED2;
			break;
		case Counter_Mode::CENTER_ALIGNED_3:
			_htim->Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED3;
			break;
		default:
			return ErrorCode::Fail;
	}

	// 重新初始化以应用新配置
	HAL_StatusTypeDef status = HAL_TIM_Base_Init(_htim);
	return (status == HAL_OK) ? ErrorCode::OK : ErrorCode::Fail;
}

/**
 * @brief 启动定时器（向上计数，无中断）
 * @return ErrorCode
 *   - OK: 启动成功
 *   - Fail: 句柄无效或启动失败
 */
ErrorCode TIM::start() {
	if (!_htim) {
		return ErrorCode::Fail;
	}
	return (HAL_TIM_Base_Start(_htim) == HAL_OK) ? ErrorCode::OK : ErrorCode::Fail;
}

/**
 * @brief 停止定时器
 * @return ErrorCode
 *   - OK: 停止成功
 *   - Fail: 句柄无效或停止失败
 */
ErrorCode TIM::stop() {
	if (!_htim) {
		return ErrorCode::Fail;
	}
	return (HAL_TIM_Base_Stop(_htim) == HAL_OK) ? ErrorCode::OK : ErrorCode::Fail;
}
