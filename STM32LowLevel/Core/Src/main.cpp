/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.cpp
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "cordic.h"
#include "crc.h"
#include "dma.h"
#include "fdcan.h"
#include "fmac.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mod_config.h"
#include "definitions.h"
#include "communication.h"

// Library headers
#include "Debug.h"
#include "CanWrapper.h"
#include "DynamixelLL.h"
#include "DynamixelControl.h"
#include "AbsoluteEncoder.h"
#include "IMU.h"
#include "Battery.h"

#include <cstring> // memcpy
#include <cstdlib> // abs (integer)

/* USB Device CDC */
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

// LED identifiers
enum class Led : uint8_t
{
    DXL = 0,
    CANBUS = 1,
    USR = 2,
    POWER = 3
};

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// CAN
static CanWrapper canW;
static DynamixelControl motorControl(canW, USART2);

// Debug
extern SerialDebug debug;

// Battery
static Battery battery;

// Health / timing
static uint32_t timeBat = 0U;
static uint32_t timeTel = 0U;
static uint32_t timeData = 0U;
static bool canActive = false;

// LED state
static uint32_t ledCanLastToggle = 0U; // debounce timestamp for LED_CAN

// Module-specific peripherals
#ifdef MODC_YAW
static AbsoluteEncoder encoderYaw(ABSOLUTE_ENCODER_ADDRESS);
#endif

#ifdef MODC_IMU
static IMU imu;
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
extern "C" void systemClockConfig(void);
extern "C" int main(void);
/* USER CODE BEGIN PFP */
static void publishOtherFeedback(uint32_t now);
static void dxlBusInit(USART_TypeDef* usart);
#ifdef DEBUG
static void i2cBusScan(void);
#endif
#ifdef MODC_ARM
static void ledHpInit(void);
static void ledHpSetBrightness(uint8_t brightness);
#endif
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static inline void ledSet(Led led, bool state)
{
    GPIO_TypeDef* port;
    uint32_t pin;
    switch (led)
    {
        case Led::DXL:
            port = LED_DXL_GPIO_Port;
            pin = LED_DXL_Pin;
            break;
        case Led::CANBUS:
            port = LED_CAN_GPIO_Port;
            pin = LED_CAN_Pin;
            break;
        case Led::USR:
            port = LED_USR_GPIO_Port;
            pin = LED_USR_Pin;
            break;
        case Led::POWER:
            port = LED_PWR_GPIO_Port;
            pin = LED_PWR_Pin;
            break;
        default:
            return;
    }
    if (state)
    {
        LL_GPIO_SetOutputPin(port, pin);
    }
    else
    {
        LL_GPIO_ResetOutputPin(port, pin);
    }
}

static inline void ledToggle(Led led)
{
    GPIO_TypeDef* port;
    uint32_t pin;
    switch (led)
    {
        case Led::DXL:
            port = LED_DXL_GPIO_Port;
            pin = LED_DXL_Pin;
            break;
        case Led::CANBUS:
            port = LED_CAN_GPIO_Port;
            pin = LED_CAN_Pin;
            break;
        case Led::USR:
            port = LED_USR_GPIO_Port;
            pin = LED_USR_Pin;
            break;
        case Led::POWER:
            port = LED_PWR_GPIO_Port;
            pin = LED_PWR_Pin;
            break;
        default:
            return;
    }
    LL_GPIO_TogglePin(port, pin);
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
extern "C" int main(void)
{

    /* USER CODE BEGIN 1 */
    /* USER CODE END 1 */

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    systemClockConfig();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_ADC1_Init();
    MX_ADC2_Init();
    MX_I2C1_Init();
    MX_SPI1_Init();
    MX_TIM1_Init();
    MX_TIM3_Init();
    MX_TIM8_Init();
    MX_UART5_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    MX_USART3_UART_Init();
    MX_USB_PCD_Init();
    MX_TIM2_Init();
    MX_CORDIC_Init();
    MX_CRC_Init();
    MX_FMAC_Init();
    MX_I2C3_Init();
    MX_FDCAN2_Init();

    /* USB Device CDC init (must come after MX_USB_PCD_Init) */
    MX_USB_Device_Init();

    /* USER CODE BEGIN 2 */

    /* Debug-mode wait: if this boot was triggered by a DTR auto-reset
     * (SFTRSTF flag set), blink the USR LED and wait for the USB host
     * to reconnect before proceeding with the rest of init.  */
    if (RCC->CSR & RCC_CSR_SFTRSTF)
    {
        /* Blink USR LED while waiting for host */
        RCC->AHB2ENR |= RCC_AHB2ENR_GPIOCEN;
        GPIOC->MODER &= ~(3U << (2U * 2U));
        GPIOC->MODER |= (1U << (2U * 2U));

        while (!CDC_IsConnected())
        {
            GPIOC->BSRR = (1U << 2U);
            for (volatile int d = 0; d < 50000; d++)
            {}
            GPIOC->BSRR = (1U << (2U + 16U));
            for (volatile int d = 0; d < 50000; d++)
            {}
        }

        /* Host connected — turn off LED and proceed */
        GPIOC->BSRR = (1U << (2U + 16U));

        /* Settle delay: let the host serial driver start its read loop
         * and begin consuming from the USB endpoint buffer. Without this,
         * the first few debug messages can be sent before the host is
         * ready to receive them, causing them to be skipped. */
        for (volatile int d = 0; d < 200000; d++)
        {}
    }

    // Debug — must be first so all subsequent prints reach USB CDC
#ifdef DEBUG
    debug.setLevel(Level::LogDebug);
    LOG_INFO("[main] Debug ready\n");
#endif

    // LEDs — power-on indicator and DXL activity hook
    ledSet(Led::POWER, true);
    DynamixelLL::setActivityCallback([]() {
        ledToggle(Led::DXL);
    });

    // CAN — begin() releases STBY, so must come after MX_FDCAN2_Init()
    canW.begin();
    LOG_INFO("[main] CAN ready\n");

#ifdef MODC_ARM
    // LED HP board PWM init (TIM2_CH4 on PA3)
    ledHpInit();
#endif

    // DXL bus init — DE pin direction and RX flush
    dxlBusInit(USART2);
    LOG_INFO("[main] DXL bus (USART2) ready\n");

    // 4. I2C bus scan — detect all devices
#ifdef DEBUG
    i2cBusScan();
#endif

    // 4a. I2C — Yaw encoder (shares I2C1 with IMU)
#ifdef MODC_YAW
    encoderYaw.setZero();
    LOG_INFO("[main] Yaw encoder ready\n");
#endif

    // 4b. I2C — IMU
#ifdef MODC_IMU
    imu.begin(IMU_ADDRESS);
    if (!imu.checkID())
    {
        LOG_WARN("[main] IMU not found at 0x%02X!\n", IMU_ADDRESS);
    }
    else
    {
        imu.enableGyro();
        imu.enableAccel();
        imu.calibrateAccel();
        imu.calibrateGyro();
        LOG_INFO("[main] IMU ready\n");
    }
#endif

    // 5. ADC — Battery (ADC1 LL)
    battery.begin();
    LOG_INFO("[main] Battery ready, %.2f V\n", battery.readVoltage());

    // Enable FDCAN error interrupts for bus-off recovery
    HAL_FDCAN_ActivateNotification(&hfdcan2,
                                   FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_WARNING | FDCAN_IT_ERROR_PASSIVE |
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                   0);
    LOG_INFO("[main] FDCAN error interrupts enabled\n");

    motorControl.start(HAL_GetTick());
    LOG_INFO("[main] Peripherals ready; starting motor initialization FSM\n");

    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        const uint32_t now = HAL_GetTick();

        // Process CAN independently of outstanding motor replies.
        uint8_t msgId = 0;
        uint8_t msgData[64] = {};
        if (canActive && now - timeData > CAN_TIMEOUT)
        {
            canActive = false;
            motorControl.stop();
            LOG_WARN("[main] CAN timeout, stop setpoints queued\n");
        }
        if (canW.readMessage(&msgId, msgData))
        {
            if (motorControl.ready() || msgId == TORQUE_ENABLE_DISABLE)
            {
                if (motorControl.ready())
                {
                    timeData = now;
                    canActive = true;
                }
#ifdef MODC_ARM
                if (msgId == LED_HP_BRIGHTNESS)
                {
                    ledHpSetBrightness(msgData[0]);
                }
                else
#endif
                {
                    motorControl.command(msgId, msgData);
                }
            }
            if (now - ledCanLastToggle >= 100U)
            {
                ledToggle(Led::CANBUS);
                ledCanLastToggle = now;
            }
        }

        // All motor transactions advance by one bounded foreground step.
        motorControl.tick(now);
#ifdef DEBUG
        motorControl.reportDmaPerformance(now);
#endif // DEBUG

        if (now - timeBat >= DT_BAT)
        {
            timeBat = now;
            if (!battery.charged())
            {
                LOG_WARN("[main] Low battery: %.2f V\n", battery.readVoltage());
            }
        }

        // Non-Dynamixel peripherals retain their existing sampling behavior.
        if (now - timeTel >= DT_TEL)
        {
            timeTel = now;
            publishOtherFeedback(now);
        }

        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
    }
    /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
extern "C" void systemClockConfig(void)
{
    LL_FLASH_SetLatency(LL_FLASH_LATENCY_4);
    while (LL_FLASH_GetLatency() != LL_FLASH_LATENCY_4)
    {}
    LL_PWR_EnableRange1BoostMode();
    LL_RCC_HSE_Enable();
    /* Wait till HSE is ready */
    while (LL_RCC_HSE_IsReady() != 1)
    {}

    LL_RCC_HSI48_Enable();
    /* Wait till HSI48 is ready */
    while (LL_RCC_HSI48_IsReady() != 1)
    {}

    LL_RCC_PLL_ConfigDomain_SYS(LL_RCC_PLLSOURCE_HSE, LL_RCC_PLLM_DIV_6, 85, LL_RCC_PLLR_DIV_2);
    LL_RCC_PLL_EnableDomain_SYS();
    LL_RCC_PLL_Enable();
    /* Wait till PLL is ready */
    while (LL_RCC_PLL_IsReady() != 1)
    {}

    LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL);
    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_2);
    /* Wait till System clock is ready */
    while (LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PLL)
    {}

    /* Insure 1us transition state at intermediate medium speed clock*/
    for (__IO uint32_t i = (170 >> 1); i != 0; i--)
        ;

    /* Set AHB prescaler*/
    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
    LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_1);
    LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);
    LL_SetSystemCoreClock(170000000);

    /* Update the time base */
    if (HAL_InitTick(TICK_INT_PRIORITY) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

#ifdef DEBUG
/**
 * Scan I2C1 bus and log all responding devices.
 * Uses robust transfer with bus recovery on errors.
 */
static void i2cBusScan(void)
{
    LOG_INFO("[I2C] Scanning bus...\n");

    // If bus is busy, try recovery first
    if (I2C1->ISR & I2C_ISR_BUSY)
    {
        LOG_INFO("[I2C] Bus busy, attempting recovery...\n");
        LL_I2C_GenerateStopCondition(I2C1);
        for (volatile uint32_t i = 0; i < 5000; i++)
            ;
        if (I2C1->ISR & I2C_ISR_BUSY)
        {
            LOG_INFO("[I2C] Recovery failed, skipping scan\n");
            return;
        }
    }

    uint8_t foundCount = 0;
    for (uint8_t addr = 8U; addr < 0x78U; addr++)
    {
        // Wait for bus ready
        uint32_t busyTo = 100000U;
        while (I2C1->ISR & I2C_ISR_BUSY)
        {
            if (--busyTo == 0U)
            {
                break;
            }
        }
        if (I2C1->ISR & I2C_ISR_BUSY)
        {
            continue;
        }

        // Clear errors
        I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;

        // Send address with 0-byte write (just to check ACK)
        LL_I2C_HandleTransfer(I2C1,
                              static_cast<uint32_t>(addr) << 1U,
                              LL_I2C_ADDRSLAVE_7BIT,
                              0U,
                              LL_I2C_MODE_AUTOEND,
                              LL_I2C_GENERATE_START_WRITE);

        uint32_t timeout = 100000U;
        while (!(I2C1->ISR & I2C_ISR_STOPF) && !(I2C1->ISR & I2C_ISR_NACKF))
        {
            if (--timeout == 0U)
            {
                break;
            }
        }

        bool nack = (I2C1->ISR & I2C_ISR_NACKF) != 0;
        bool stopf = (I2C1->ISR & I2C_ISR_STOPF) != 0;

        if (nack)
        {
            I2C1->ICR = I2C_ICR_NACKCF;
        }
        if (stopf)
        {
            I2C1->ICR = I2C_ICR_STOPCF;
        }

        if (stopf && !nack)
        {
            LOG_INFO("[I2C] Device found at 0x%02X\n", addr);
            foundCount++;
        }
    }
    LOG_INFO("[I2C] Scan complete, %d device(s) found\n", foundCount);
}
#endif

/**
 * Initialize a DXL bus: set DE pin to RX mode and flush stale RX data.
 * Must be called once after MX_USARTx_UART_Init().
 */
static void dxlBusInit(USART_TypeDef* usart)
{
    // All motors on USART2 — DE pin is PA1
    LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_1); // DXL1_DE = LOW (RX mode)

    LL_USART_RequestRxDataFlush(usart);
}

#ifdef MODC_ARM
/**
 * Initialise LED HP board PWM control on TIM2_CH4 (PA3).
 * PWM frequency ~10 kHz for flicker-free dimming.
 */
static void ledHpInit(void)
{
    // TIM2 is already configured by MX_TIM2_Init(), but the counter
    // and CH4 output are not enabled. Fix the ARR and enable.

    // Disable timer before reconfiguration
    LL_TIM_DisableCounter(TIM2);

    // Set ARR for ~10 kHz PWM: 170 MHz / 10000 = 17000
    LL_TIM_SetAutoReload(TIM2, 16999U);

    // Set initial duty cycle = 0% (LEDs off)
    // Inverted logic: compare = ARR means 0% duty = LEDs off
    LL_TIM_OC_SetCompareCH4(TIM2, 16999U);

    // Enable CH4 output
    LL_TIM_CC_EnableChannel(TIM2, LL_TIM_CHANNEL_CH4);

    // Enable auto-reload preload
    LL_TIM_EnableARRPreload(TIM2);

    // Start counter
    LL_TIM_EnableCounter(TIM2);

    LOG_INFO("[LED_HP] PWM init: TIM2_CH4 PA3, ARR=%u\n", (unsigned)LL_TIM_GetAutoReload(TIM2));
}

/**
 * Set LED HP board brightness.
 * @param brightness 0 = off, 255 = max brightness
 */
static void ledHpSetBrightness(uint8_t brightness)
{
    // Map 0-255 to 0-ARR for linear brightness
    // Inverted: the LED HP board enable is active-low through the N-FET stage,
    // so 0% duty (compare=0) = LEDs ON, 100% duty (compare=ARR) = LEDs OFF.
    uint32_t arr = LL_TIM_GetAutoReload(TIM2);
    uint32_t compare = ((uint32_t)(255U - brightness) * arr) / 255U;
    LL_TIM_OC_SetCompareCH4(TIM2, compare);

    LOG_DEBUG("[LED_HP] brightness=%u compare=%u\n", brightness, (unsigned)compare);
}
#endif // MODC_ARM

/**
 * Send telemetry CAN frames at DT_TEL cadence.
 */
static void publishOtherFeedback(uint32_t now)
{
#ifdef MODC_YAW
    float yawAngle = encoderYaw.readAngle();
    canW.sendMessage(JOINT_YAW_FEEDBACK, &yawAngle, 4U);
    LOG_DEBUG("[Yaw] Angle: %.2f deg\n", yawAngle);
#endif

#ifdef MODC_IMU
    imu.update();
// MK2_MOD3 has IMU rotated 90 deg, so roll/pitch are swapped and negative
#if MODULE_DEFINE == MK2_MOD3
    float imuRoll = -imu.getRoll();
    float imuPitch = -imu.getPitch();
    canW.sendMessage(JOINT_ROLL_FEEDBACK, &imuPitch, 4U);
    canW.sendMessage(JOINT_PITCH_FEEDBACK, &imuRoll, 4U);
// MK2_MOD1 has IMU flipped 180 deg, so pitch is negative
#elif MODULE_DEFINE == MK2_MOD1
    float imuRoll = imu.getRoll();
    float imuPitch = -imu.getPitch();
    canW.sendMessage(JOINT_ROLL_FEEDBACK, &imuRoll, 4U);
    canW.sendMessage(JOINT_PITCH_FEEDBACK, &imuPitch, 4U);
// MK2_MOD2 has IMU in standard orientation, so direct mapping
#elif MODULE_DEFINE == MK2_MOD2
    float imuRoll = imu.getRoll();
    float imuPitch = imu.getPitch();
    canW.sendMessage(JOINT_ROLL_FEEDBACK, &imuRoll, 4U);
    canW.sendMessage(JOINT_PITCH_FEEDBACK, &imuPitch, 4U);
#endif
    LOG_DEBUG("[IMU] Roll: %.2f deg, Pitch: %.2f deg\n", imuRoll, imuPitch);
#endif // MODC_IMU

    // Battery voltage — all modules, low frequency (0.2 Hz)
    {
        static uint32_t lastBatCan = 0U;
        if (now - lastBatCan >= DT_BAT_CAN)
        {
            lastBatCan = now;
            float vbat = battery.readVoltage();
            canW.sendMessage(BATTERY_VOLTAGE, &vbat, 4U);
        }
    }
}

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1)
    {}
    /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t* file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/* USER CODE BEGIN CAN_Error_Handler */

/**
 * @brief  FDCAN error callback — handles bus-off and error states.
 *         Called by the HAL when FDCAN error interrupts fire.
 * @param  hfdcan FDCAN handle
 */
void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef* hfdcan)
{
    uint32_t psr = READ_REG(hfdcan->Instance->PSR);
    uint32_t bo = (psr & FDCAN_PSR_BO_Msk) >> FDCAN_PSR_BO_Pos;

    if (bo)
    {
        LOG_WARN("[CAN] BUS-OFF detected! Initiating recovery...\n");

        /* Clear the bus-off interrupt flag */
        WRITE_REG(hfdcan->Instance->IR, FDCAN_IR_BO);

        /* Request recovery from bus-off: clear INIT bit so the FDCAN
         * peripheral can re-integrate with the bus after 128 occurrences
         * of 11 recessive bits */
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);

        LOG_INFO("[CAN] Bus-off recovery initiated\n");
    }
}

/* USER CODE END CAN_Error_Handler */
