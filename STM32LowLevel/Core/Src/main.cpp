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

// Beak gripper state (MODC_ARM only)
enum class BeakState : uint8_t
{
    IDLE,     ///< No active command, motor at last known position
    GRIPPING, ///< Close command sent, waiting for load/position confirmation
    HOLDING,  ///< Grip confirmed, maintaining position with hold PWM
    OPENING   ///< Open command sent, moving to open position
};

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
#ifdef MODC_EFUSE
constexpr float EFUSE_VREF = 3.3f;
constexpr float EFUSE_ADC_MAX = 4095.0f;
constexpr float EFUSE_IMON_GAIN = 511.0f * 246e-6f; // TPS25982 (SLVSGT5)
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
#ifdef MODC_EFUSE
static float efuse1Current = 0.0f;
static float efuse2Current = 0.0f;
static uint8_t efuseFaultMask = 0U; // Bit 0 = EFUSE1 fault, Bit 1 = EFUSE2 fault
#endif

// CAN
static CanWrapper canW;

// Debug
extern SerialDebug debug;

// Traction motors (all modules)
static DynamixelLL dxlTraction(USART2, 0); // sync/broadcast handle
static DynamixelLL motLeft(USART2, SERVO_TRACTION_L_ID);
static DynamixelLL motRight(USART2, SERVO_TRACTION_R_ID);
static const uint8_t tractionIds[] = {SERVO_TRACTION_R_ID, SERVO_TRACTION_L_ID};
static float speedsDxl[2] = {0.0f, 0.0f};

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

#ifdef MODC_ARM
// Arm Dynamixel motors (all on USART2 bus, position control)
static DynamixelLL armBaseSync(USART2, 0);   // sync handle for J1a/J1b differential pair
static DynamixelLL armMotionSync(USART2, 0); // sync handle for six-joint velocity messages
static DynamixelLL armMot1a(USART2, SERVO_ARM_1A_PITCH_ID);
static DynamixelLL armMot1b(USART2, SERVO_ARM_1B_PITCH_ID);
static DynamixelLL armMot2(USART2, SERVO_ARM_2_PITCH_ID);
static DynamixelLL armMot3(USART2, SERVO_ARM_3_ROLL_ID);
static DynamixelLL armMot4(USART2, SERVO_ARM_4_PITCH_ID);
static DynamixelLL armMot5(USART2, SERVO_ARM_5_ROLL_ID);
static DynamixelLL armMot6(USART2, SERVO_ARM_6_BEAK_ID);
static const uint8_t armBaseMotorIds[] = {SERVO_ARM_1A_PITCH_ID, SERVO_ARM_1B_PITCH_ID};
static const uint8_t armMotionMotorIds[] = {SERVO_ARM_1A_PITCH_ID,
                                            SERVO_ARM_1B_PITCH_ID,
                                            SERVO_ARM_2_PITCH_ID,
                                            SERVO_ARM_3_ROLL_ID,
                                            SERVO_ARM_4_PITCH_ID,
                                            SERVO_ARM_5_ROLL_ID};

// Arm home positions (DXL ext-pos units) — default from definitions.h ARM_DEFAULT_HOME
static const int32_t armDefaults[] = ARM_DEFAULT_HOME;
static int32_t armPos0Mot1Lr[2] = {armDefaults[0], armDefaults[1]};
static int32_t armPos0Mot2 = armDefaults[2];
static int32_t armPos0Mot3 = armDefaults[3];
static int32_t armPos0Mot4 = armDefaults[4];
static int32_t armPos0Mot5 = armDefaults[5];
static int32_t armPos0Mot6 = armDefaults[6];

// Beak gripper state
static BeakState beakState = BeakState::IDLE;
static uint32_t beakMotionStartMs = 0U;
static uint32_t beakTempCheckMs = 0U; ///< Timestamp of last thermal check in HOLDING

#endif // MODC_ARM

#ifdef MODC_JOINT
// Joint Dynamixel motors (USART2 bus)
static DynamixelLL jointDxl(USART2, 0); // sync handle for pitch 1a/1b
static DynamixelLL jointMot1L(USART2, SERVO_JOINT_LEFT_ID);
static DynamixelLL jointMot1R(USART2, SERVO_JOINT_RIGHT_ID);
static DynamixelLL jointMot2(USART2, SERVO_JOINT_ROLL_ID);
static const uint8_t jointIds[] = {SERVO_JOINT_LEFT_ID, SERVO_JOINT_RIGHT_ID};

// Joint home positions
static int32_t jointPos0Mot1Lr[2] = {0, 0};
static int32_t jointPos0Mot2 = 0;

// Joint live setpoint state
static int32_t jointPosMot1Lr[2] = {0, 0};
static int32_t jointOldPosMot1Lr[2] = {0, 0};
static int32_t jointPosMot2 = 0;
#endif

#ifdef MODC_CABLE_ROL
// Cable roll Dynamixel motor (USART2 bus, ID 10)
static DynamixelLL cableRolMotor(USART2, SERVO_CABLE_ROL_ID);
static int32_t cableRolPos0 = 0;    ///< Home position (DXL units)
static int32_t cableRolPos = 0;     ///< Current setpoint (DXL units)
static int32_t cableRolOldPos = 0;  ///< Previous setpoint for deadzone
static bool cableRolActive = false; ///< True when cable roll has been initialized
// Active compliance state
static uint32_t cableRolCtrlMs = 0U;                             ///< Timestamp of last control step
static int16_t cableRolTargetCurrent = CABLE_ROL_TARGET_CURRENT; ///< Target current (= desired tension)
static bool cableRolCompliance = false;                          ///< True when active compliance is enabled
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
extern "C" void systemClockConfig(void);
extern "C" int main(void);
/* USER CODE BEGIN PFP */
static void sendFeedback(void);
static void handleSetpoint(uint8_t msgId, const uint8_t* msgData);
static void dxlBusInit(USART_TypeDef* usart);
static void dxlTractionInit(void);
#ifdef DEBUG
static void i2cBusScan(void);
#endif
#ifdef MODC_ARM
static void dxlArmInit(void);
static bool loadHomePositions(void);
static bool saveHomePositions(void);
static void tickBeakStateMachine(uint32_t now);
static void homeArm(void);
#endif
#ifdef MODC_ARM
static void ledHpInit(void);
static void ledHpSetBrightness(uint8_t brightness);
#endif
#ifdef MODC_JOINT
static void DXL_JOINT_INIT(void);
#endif

#ifdef MODC_CABLE_ROL
static void DXL_CABLE_ROL_INIT(void);
static void tickCableRolCompliance(uint32_t now);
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

#ifdef MODC_EFUSE
static void efuseInit(void)
{
    // Configure ADC1 CH15 (PB0 = EFUSE2_IMON) while ADC1 is still disabled
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_15, LL_ADC_SAMPLINGTIME_24CYCLES_5);
    LL_ADC_SetChannelSingleDiff(ADC1, LL_ADC_CHANNEL_15, LL_ADC_SINGLE_ENDED);

    // Increase ADC2 CH5 (PC4 = EFUSE1_IMON) sampling time for accurate IMON reading
    LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_5, LL_ADC_SAMPLINGTIME_24CYCLES_5);

    // Calibrate and enable ADC2 (ADC1 is calibrated and enabled by battery.begin())
    LL_ADC_StartCalibration(ADC2, LL_ADC_SINGLE_ENDED);
    while (LL_ADC_IsCalibrationOnGoing(ADC2) != 0U)
    {}
    HAL_Delay(1U);

    LL_ADC_ClearFlag_ADRDY(ADC2);
    LL_ADC_Enable(ADC2);
    while (LL_ADC_IsActiveFlag_ADRDY(ADC2) == 0U)
    {}
}

static uint16_t readAdcLl(ADC_TypeDef* adc, uint32_t channel)
{
    LL_ADC_REG_SetSequencerRanks(adc, LL_ADC_REG_RANK_1, channel);
    LL_ADC_ClearFlag_EOC(adc);
    LL_ADC_REG_StartConversion(adc);
    while (LL_ADC_IsActiveFlag_EOC(adc) == 0U)
    {}
    return LL_ADC_REG_ReadConversionData12(adc);
}

static float calculateEfuseCurrent(uint16_t adcRaw)
{
    float vImon = (static_cast<float>(adcRaw) / EFUSE_ADC_MAX) * EFUSE_VREF;
    return vImon / EFUSE_IMON_GAIN;
}

static void updateEfuseMonitoring(void)
{
    // 1. Read Power-Good pins every main loop cycle (active-low: 0 = fault, 1 = OK)
    if (LL_GPIO_IsInputPinSet(EFUSE1_PG_GPIO_Port, EFUSE1_PG_Pin) == 0U)
    {
        efuseFaultMask |= (1U << 0);
    }
    if (LL_GPIO_IsInputPinSet(EFUSE2_PG_GPIO_Port, EFUSE2_PG_Pin) == 0U)
    {
        efuseFaultMask |= (1U << 1);
    }

    // 2. Sample EFUSE1_IMON on ADC2 IN5 (PC4)
    uint16_t adc2Raw = readAdcLl(ADC2, LL_ADC_CHANNEL_5);
    efuse1Current = calculateEfuseCurrent(adc2Raw);

    // 3. Sample EFUSE2_IMON on ADC1 IN15 (PB0), then restore CH1 for Battery
    uint16_t adc1Raw = readAdcLl(ADC1, LL_ADC_CHANNEL_15);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_1);
    efuse2Current = calculateEfuseCurrent(adc1Raw);
}
#endif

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

    // Critical delay for Dynamixel motor power-up stabilization
    // This is needed for normal power-on to ensure
    // motors are ready for initialization commands
    HAL_Delay(200);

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

    // DXL traction — Dynamixel boot sequence
    dxlTractionInit();
    LOG_INFO("[main] Traction DXL ready\n");

#ifdef MODC_ARM
    dxlArmInit();
    LOG_INFO("[main] Arm DXL ready\n");
#endif

#ifdef MODC_JOINT
    DXL_JOINT_INIT();
    LOG_INFO("[main] Joint DXL ready\n");
#endif

#ifdef MODC_CABLE_ROL
    DXL_CABLE_ROL_INIT();
    LOG_INFO("[main] Cable roll DXL ready\n");
#endif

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

#ifdef MODC_EFUSE
    efuseInit();
    LOG_INFO("[main] eFuse ADC2/ADC1 monitor ready\n");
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

    LOG_INFO("[main] Init complete, entering main loop\n");

    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        uint32_t now = HAL_GetTick();

        // Health checks (1 Hz)
        if (now - timeBat >= DT_BAT)
        {
            timeBat = now;
            if (!battery.charged())
            {
                LOG_WARN("[main] Low battery: %.2f V\n", battery.readVoltage());
            }
        }

        // Telemetry / feedback (25 Hz)
        if (now - timeTel >= DT_TEL)
        {
            timeTel = now;
            sendFeedback();
        }

        // Receive CAN setpoint
        uint8_t msgId;
        uint8_t msgData[64];
        if (canW.readMessage(&msgId, msgData))
        {
            timeData = now;
            canActive = true;
            handleSetpoint(msgId, msgData);
            // LED_CAN activity blink — debounced so individual frames stay visible
            if (now - ledCanLastToggle >= 100U)
            {
                ledToggle(Led::CANBUS);
                ledCanLastToggle = now;
            }
        }
        else if (canActive && (now - timeData > CAN_TIMEOUT))
        {
            // CAN silence timeout — stop all motors
            canActive = false;
            speedsDxl[0] = 0.0f;
            speedsDxl[1] = 0.0f;
            dxlTraction.setGoalVelocityRpm(speedsDxl);
            LOG_WARN("[main] CAN timeout, motors stopped\n");
        }

#ifdef MODC_ARM
        // Beak gripper state machine
        tickBeakStateMachine(now);
#endif // MODC_ARM

        <<<<<<< HEAD
#ifdef MODC_CABLE_ROL
            // Cable roll active compliance control
            tickCableRolCompliance(now);
#endif // MODC_CABLE_ROL
        == == == =
#ifdef MODC_EFUSE
                     updateEfuseMonitoring();
#endif
        >>>>>>> 4c6aace (eFuse current monitoring)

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

    while (LL_USART_IsActiveFlag_RXNE(usart))
    {
        (void)LL_USART_ReceiveData8(usart);
    }
}

/**
 * Traction motor initialisation sequence (velocity control mode).
 * Must be called after MX_USART2_UART_Init() and dxlBusInit(USART2).
 */
static void dxlTractionInit(void)
{
    static const uint8_t n = sizeof(tractionIds) / sizeof(tractionIds[0]);

    // Disable torque first for safe reconfiguration
    motLeft.setTorqueEnable(false);
    motRight.setTorqueEnable(false);
    HAL_Delay(10U);

    // Status return level 2 — respond to all instructions
    motLeft.setStatusReturnLevel(2U);
    motRight.setStatusReturnLevel(2U);
    HAL_Delay(10U);

    // Drive mode: right motor needs reverseMode=true (opposite mounting)
    motLeft.setDriveMode(false, false, false);
    motRight.setDriveMode(false, false, true);
    HAL_Delay(10U);

    // Operating mode 1 = velocity control
    dxlTraction.enableSync(tractionIds, n);
    dxlTraction.setOperatingMode(1U);

    // Instant velocity response (profile acceleration = 0)
    dxlTraction.setProfileAcceleration(0U);
    HAL_Delay(10U);

    // Enable torque
    motLeft.setTorqueEnable(true);
    motRight.setTorqueEnable(true);
    LOG_INFO("[DXL] Traction init: torque ON\n");
}

#ifdef MODC_ARM
/**
 * Load arm home positions from the last Flash page (HOME_FLASH_PAGE_ADDR).
 * Returns true and overwrites ARM_pos0_* if the magic sentinel is valid;
 * returns false and leaves the compiled defaults untouched otherwise.
 */
static bool loadHomePositions(void)
{
    const uint32_t* p = reinterpret_cast<const uint32_t*>(HOME_FLASH_PAGE_ADDR);

    if (p[7] != HOME_FLASH_MAGIC)
    {
        LOG_INFO("[Flash] No saved home — using compiled defaults\n");
        return false;
    }

    armPos0Mot1Lr[0] = static_cast<int32_t>(p[0]);
    armPos0Mot1Lr[1] = static_cast<int32_t>(p[1]);
    armPos0Mot2 = static_cast<int32_t>(p[2]);
    armPos0Mot3 = static_cast<int32_t>(p[3]);
    armPos0Mot4 = static_cast<int32_t>(p[4]);
    armPos0Mot5 = static_cast<int32_t>(p[5]);
    armPos0Mot6 = static_cast<int32_t>(p[6]);

    LOG_INFO("[Flash] Home positions loaded from Flash\n");
    return true;
}

/**
 * Write arm home positions to the last Flash page (HOME_FLASH_PAGE_ADDR).
 * Sequence: unlock → page erase → 4 × DWORD writes → lock.
 */
static bool saveHomePositions(void)
{
    // Pack 7 home positions + sentinel into 8-word (32-byte) buffer
    uint32_t buf[8];
    buf[0] = static_cast<uint32_t>(armPos0Mot1Lr[0]);
    buf[1] = static_cast<uint32_t>(armPos0Mot1Lr[1]);
    buf[2] = static_cast<uint32_t>(armPos0Mot2);
    buf[3] = static_cast<uint32_t>(armPos0Mot3);
    buf[4] = static_cast<uint32_t>(armPos0Mot4);
    buf[5] = static_cast<uint32_t>(armPos0Mot5);
    buf[6] = static_cast<uint32_t>(armPos0Mot6);
    buf[7] = HOME_FLASH_MAGIC;

    HAL_FLASH_Unlock();

    // Erase the target page (Bank 2, page 127, 2 KB)
    FLASH_EraseInitTypeDef eraseInit;
    eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
    eraseInit.Banks = HOME_FLASH_BANK;
    eraseInit.Page = HOME_FLASH_PAGE_NUM;
    eraseInit.NbPages = 1U;
    uint32_t pageError = 0U;

    if (HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK)
    {
        HAL_FLASH_Lock();
        LOG_WARN("[Flash] Erase failed (page error 0x%08lX)\n", pageError);
        return false;
    }

    // Write 4 DWORDs: each DWORD = two consecutive uint32_t values
    // Little-endian: lower 32 bits → addr+0, upper 32 bits → addr+4
    for (uint32_t i = 0U; i < 4U; i++)
    {
        uint64_t dword = static_cast<uint64_t>(buf[i * 2U]) | (static_cast<uint64_t>(buf[i * 2U + 1U]) << 32U);
        uint32_t addr = HOME_FLASH_PAGE_ADDR + (i * 8U);

        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr, dword) != HAL_OK)
        {
            HAL_FLASH_Lock();
            LOG_WARN("[Flash] Write failed at offset %lu\n", i * 8U);
            return false;
        }
    }

    HAL_FLASH_Lock();
    LOG_INFO("[Flash] Home positions saved to Flash\n");
    return true;
}

/**
 * Initialise all 7 arm Dynamixel motors on USART2.
 * Must be called at startup and after REBOOT_ARM.
 * Enables DE mode, configures sync group, drive modes,
 * extended-position operating mode, profiles, then enables torque.
 */
static void dxlArmInit(void)
{

    // Disable torque for safe reconfiguration
    armMot1a.setTorqueEnable(false);
    armMot1b.setTorqueEnable(false);
    armMot2.setTorqueEnable(false);
    armMot3.setTorqueEnable(false);
    armMot4.setTorqueEnable(false);
    armMot5.setTorqueEnable(false);
    armMot6.setTorqueEnable(false);
    HAL_Delay(10U);

    // Status return level 2 — respond to all instructions
    armMot1a.setStatusReturnLevel(2U);
    armMot1b.setStatusReturnLevel(2U);
    armMot2.setStatusReturnLevel(2U);
    armMot3.setStatusReturnLevel(2U);
    armMot4.setStatusReturnLevel(2U);
    armMot5.setStatusReturnLevel(2U);
    armMot6.setStatusReturnLevel(2U);
    HAL_Delay(10U);

    // Register J1a/J1b as sync group for differential control
    armBaseSync.enableSync(armBaseMotorIds, sizeof(armBaseMotorIds));
    armMotionSync.enableSync(armMotionMotorIds, sizeof(armMotionMotorIds));

    // Drive mode: all arms — normal mode (no reverseMode, no time-based profile)
    armMot1a.setDriveMode(false, false, false);
    armMot1b.setDriveMode(false, false, false);
    armMot2.setDriveMode(false, false, false);
    armMot3.setDriveMode(false, false, false);
    armMot4.setDriveMode(false, false, false);
    armMot5.setDriveMode(false, false, false);
    armMot6.setDriveMode(false, false, false);
    HAL_Delay(10U);

    // Operating mode: J1a, J1b, J2, J3, J4, J5 = velocity control (mode 1)
    // J6 (beak) remains in extended position control (mode 4)
    armBaseSync.setOperatingMode(1U);
    armMot2.setOperatingMode(1U);
    armMot3.setOperatingMode(1U);
    armMot4.setOperatingMode(1U);
    armMot5.setOperatingMode(1U);
    armMot6.setOperatingMode(4U);
    HAL_Delay(10U);

    // Velocity profile: 0 = instant response (no acceleration ramping)
    armMot1a.setProfileAcceleration(0U);
    armMot1b.setProfileAcceleration(0U);
    armMot2.setProfileAcceleration(0U);
    armMot3.setProfileAcceleration(0U);
    armMot4.setProfileAcceleration(0U);
    armMot5.setProfileAcceleration(0U);
    HAL_Delay(10U);

    // Read current positions for reference (needed for velocity initialization)
    int32_t cur1Lr[2];
    int32_t cur2, cur3, cur4, cur5, cur6;
    bool ok = armBaseSync.getPresentPosition(cur1Lr) == 0 && armMot2.getPresentPosition(cur2) == 0 &&
              armMot3.getPresentPosition(cur3) == 0 && armMot4.getPresentPosition(cur4) == 0 &&
              armMot5.getPresentPosition(cur5) == 0 && armMot6.getPresentPosition(cur6) == 0;

    if (!ok)
    {
        LOG_WARN("[ARM_INIT] Position read failed — torque not enabled\n");
        return;
    }

    // Send zero velocity to all arm joints (J1a-J5) BEFORE enabling torque
    // In velocity control mode, zero velocity = hold current position
    {
        float zeroVel1Lr[2] = {0.0f, 0.0f};
        armBaseSync.setGoalVelocityRpm(zeroVel1Lr);
    }
    armMot2.setGoalVelocityRpm(0.0f);
    armMot3.setGoalVelocityRpm(0.0f);
    armMot4.setGoalVelocityRpm(0.0f);
    armMot5.setGoalVelocityRpm(0.0f);
    armMot6.setGoalPWM(0); // Beak in position mode needs zero PWM to hold
    HAL_Delay(10U);

    // Enable torque — motors will hold current position via velocity control
    armMot1a.setTorqueEnable(true);
    armMot1b.setTorqueEnable(true);
    armMot2.setTorqueEnable(true);
    armMot3.setTorqueEnable(true);
    armMot4.setTorqueEnable(true);
    armMot5.setTorqueEnable(true);
    armMot6.setTorqueEnable(true);
    HAL_Delay(10U);

    // Load home positions — flash overrides compiled defaults
    armPos0Mot1Lr[0] = armDefaults[0];
    armPos0Mot1Lr[1] = armDefaults[1];
    armPos0Mot2 = armDefaults[2];
    armPos0Mot3 = armDefaults[3];
    armPos0Mot4 = armDefaults[4];
    armPos0Mot5 = armDefaults[5];
    armPos0Mot6 = armDefaults[6];
    (void)loadHomePositions();

    // J6 (beak) uses position control - set to home position
    armMot6.setGoalPositionEpcm(armPos0Mot6);

    // Home arm to calibrated positions
    homeArm();

    LOG_INFO("[ARM_INIT] Arm DXL initialised\n");
}

/**
 * Advance the beak gripper state machine one step.
 *
 * Thermal protection in HOLDING: every BEAK_TEMP_CHECK_MS, halve PWM if
 * temp >= BEAK_TEMP_LIMIT. Transition to IDLE on HW error.
 *
 * @param now HAL_GetTick() snapshot from the current loop iteration.
 */
static void tickBeakStateMachine(uint32_t now)
{
    if (beakState == BeakState::GRIPPING)
    {
        int16_t load = 0;
        int32_t pos = 0;
        armMot6.getCurrentLoad(load);
        armMot6.getPresentPosition(pos);

        bool loadDetected = abs(load) >= BEAK_LOAD_THRESHOLD;
        bool posReached = abs(pos - BEAK_POS_CLOSE) <= BEAK_POS_TOLERANCE;
        bool timedOut = (now - beakMotionStartMs) > BEAK_TIMEOUT_MS;

        if (loadDetected || posReached || timedOut)
        {
            // Grip confirmed — hold at the target close position (not current pos)
            // Do NOT overwrite goal position; just reduce PWM for holding
            armMot6.setGoalPWM(BEAK_HOLD_PWM);
            beakState = BeakState::HOLDING;
            beakTempCheckMs = now;
            LOG_INFO("[beak] GRIPPING->HOLDING%s (pos=%d)\n",
                     timedOut     ? " (timeout)"
                     : posReached ? " (pos)"
                                  : " (load)",
                     pos);
        }
    }
    else if (beakState == BeakState::OPENING)
    {
        int32_t pos = 0;
        armMot6.getPresentPosition(pos);

        bool posReached = abs(pos - BEAK_POS_OPEN) <= BEAK_POS_TOLERANCE;

        if (posReached)
        {
            // Open complete — hold at target position
            armMot6.setGoalPositionEpcm(BEAK_POS_OPEN);
            armMot6.setGoalPWM(BEAK_FULL_PWM);
            beakState = BeakState::IDLE;
            LOG_INFO("[beak] OPENING->IDLE (pos reached)\n");
        }
        // Note: no timeout handling — if motor hasn't reached position,
        // keep trying. The goal position is already set by handleSetpoint.
    }
    else if (beakState == BeakState::HOLDING)
    {
        // Current-based hold control: adjust PWM to maintain target load
        if ((now - beakTempCheckMs) >= BEAK_HOLD_CTRL_MS)
        {
            beakTempCheckMs = now;

            int16_t currentLoad = 0;
            armMot6.getCurrentLoad(currentLoad);

            // Simple P-controller: adjust PWM based on load error
            int16_t loadError = BEAK_HOLD_TARGET_LOAD - abs(currentLoad);
            int16_t pwmAdjustment = BEAK_HOLD_KP * loadError;

            int16_t newPWM = BEAK_HOLD_PWM + pwmAdjustment;
            if (newPWM < BEAK_HOLD_MIN_PWM)
            {
                newPWM = BEAK_HOLD_MIN_PWM;
            }
            if (newPWM > BEAK_HOLD_MAX_PWM)
            {
                newPWM = BEAK_HOLD_MAX_PWM;
            }

            armMot6.setGoalPWM(newPWM);

            // Safety: check temperature
            uint8_t temp = 0U;
            armMot6.getPresentTemperature(temp);
            if (temp >= BEAK_TEMP_LIMIT)
            {
                armMot6.setGoalPWM(BEAK_HOLD_MIN_PWM);
                LOG_WARN("[beak] Thermal: %u degC >= %u degC limit, PWM min\n", temp, (uint8_t)BEAK_TEMP_LIMIT);
            }

            // Safety: check hardware error
            uint8_t hwErr = 0U;
            armMot6.getHardwareErrorStatus(hwErr);
            if (hwErr != 0U)
            {
                beakState = BeakState::IDLE;
                LOG_WARN("[beak] HW error 0x%02X in HOLDING -> IDLE\n", hwErr);
            }
        }
    }
    // BeakState::IDLE — nothing to do
}
#endif // MODC_ARM

#ifdef MODC_ARM
/**
 * Home the arm to calibrated positions.
 * This is a blocking function that waits for homing to complete.
 * Uses velocity control to move each joint toward its home position.
 */
static void homeArm(void)
{
    constexpr uint32_t HOME_TIMEOUT_MS = 5000U;

    auto stopArm = []() {
        armMot1a.setGoalVelocityRpm(0.0f);
        armMot1b.setGoalVelocityRpm(0.0f);
        armMot2.setGoalVelocityRpm(0.0f);
        armMot3.setGoalVelocityRpm(0.0f);
        armMot4.setGoalVelocityRpm(0.0f);
        armMot5.setGoalVelocityRpm(0.0f);
    };

    LOG_INFO("[ARM_HOME] Starting closed-loop homing\n");
    const uint32_t startMs = HAL_GetTick();

    while (HAL_GetTick() - startMs < HOME_TIMEOUT_MS)
    {
        int32_t currentJ1[2], currentJ2, currentJ3, currentJ4, currentJ5;
        if (armBaseSync.getPresentPosition(currentJ1) != 0 || armMot2.getPresentPosition(currentJ2) != 0 ||
            armMot3.getPresentPosition(currentJ3) != 0 || armMot4.getPresentPosition(currentJ4) != 0 ||
            armMot5.getPresentPosition(currentJ5) != 0)
        {
            stopArm();
            LOG_WARN("[ARM_HOME] Position read failed; velocities stopped\n");
            return;
        }

        const int32_t errorJ1a = armPos0Mot1Lr[0] - currentJ1[0];
        const int32_t errorJ1b = armPos0Mot1Lr[1] - currentJ1[1];
        const int32_t errorJ2 = armPos0Mot2 - currentJ2;
        const int32_t errorJ3 = armPos0Mot3 - currentJ3;
        const int32_t errorJ4 = armPos0Mot4 - currentJ4;
        const int32_t errorJ5 = armPos0Mot5 - currentJ5;

        const bool j1aDone = abs(errorJ1a) <= ARM_HOME_POS_TOLERANCE;
        const bool j1bDone = abs(errorJ1b) <= ARM_HOME_POS_TOLERANCE;
        const bool j2Done = abs(errorJ2) <= ARM_HOME_POS_TOLERANCE;
        const bool j3Done = abs(errorJ3) <= ARM_HOME_POS_TOLERANCE;
        const bool j4Done = abs(errorJ4) <= ARM_HOME_POS_TOLERANCE;
        const bool j5Done = abs(errorJ5) <= ARM_HOME_POS_TOLERANCE;

        armMot1a.setGoalVelocityRpm(j1aDone ? 0.0f : errorJ1a * DXL_TO_RAD / ARM_HOME_TIME_SEC / DXL_RPM_TO_RAD_S);
        armMot1b.setGoalVelocityRpm(j1bDone ? 0.0f : errorJ1b * DXL_TO_RAD / ARM_HOME_TIME_SEC / DXL_RPM_TO_RAD_S);
        armMot2.setGoalVelocityRpm(j2Done ? 0.0f : errorJ2 * DXL_TO_RAD / ARM_HOME_TIME_SEC / DXL_RPM_TO_RAD_S);
        armMot3.setGoalVelocityRpm(j3Done ? 0.0f : errorJ3 * DXL_TO_RAD / ARM_HOME_TIME_SEC / DXL_RPM_TO_RAD_S);
        armMot4.setGoalVelocityRpm(j4Done ? 0.0f : errorJ4 * DXL_TO_RAD / ARM_HOME_TIME_SEC / DXL_RPM_TO_RAD_S);
        armMot5.setGoalVelocityRpm(j5Done ? 0.0f : errorJ5 * DXL_TO_RAD / ARM_HOME_TIME_SEC / DXL_RPM_TO_RAD_S);

        if (j1aDone && j1bDone && j2Done && j3Done && j4Done && j5Done)
        {
            stopArm();
            LOG_INFO("[ARM_HOME] Homing complete\n");
            return;
        }
        HAL_Delay(20U);
    }

    stopArm();
    LOG_WARN("[ARM_HOME] Homing timeout; velocities stopped\n");
}
#endif // MODC_ARM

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

#ifdef MODC_JOINT
/**
 * Initialise all 3 joint Dynamixel motors on USART2.
 * Must be called at startup. Mirrors MODC_ARM_INIT() pattern.
 */
static void DXL_JOINT_INIT(void)
{
    jointMot1L.setTorqueEnable(false);
    jointMot1R.setTorqueEnable(false);
    // jointMot2.setTorqueEnable(false);
    HAL_Delay(10U);

    jointMot1L.setStatusReturnLevel(2U);
    jointMot1R.setStatusReturnLevel(2U);
    // jointMot2.setStatusReturnLevel(2U);
    HAL_Delay(10U);

    jointDxl.enableSync(jointIds, sizeof(jointIds));
    HAL_Delay(10U);

    jointMot1L.setDriveMode(false, false, false);
    jointMot1R.setDriveMode(false, false, false);
    // jointMot2.setDriveMode(false, false, false);
    HAL_Delay(10U);

    jointMot1L.setOperatingMode(4U);
    jointMot1R.setOperatingMode(4U);
    // jointMot2.setOperatingMode(4U);
    HAL_Delay(10U);

    jointMot1L.setProfileVelocity(JOINT_PROFILE_VELOCITY);
    jointMot1L.setProfileAcceleration(JOINT_PROFILE_ACCELERATION);
    jointMot1R.setProfileVelocity(JOINT_PROFILE_VELOCITY);
    jointMot1R.setProfileAcceleration(JOINT_PROFILE_ACCELERATION);
    // jointMot2.setProfileVelocity(JOINT_PROFILE_VELOCITY);
    // jointMot2.setProfileAcceleration(JOINT_PROFILE_ACCELERATION);
    HAL_Delay(10U);

    // Enable torque
    jointMot1L.setTorqueEnable(true);
    jointMot1R.setTorqueEnable(true);
    // jointMot2.setTorqueEnable(true);
    HAL_Delay(10U);

    int32_t cur_1LR[2];
    // int32_t cur_2;
    // jointMot2 commented out since no roll motor on the joint module is installed yet
    bool ok = jointDxl.getPresentPosition(cur_1LR) == 0; // && jointMot2.getPresentPosition(cur_2) == 0;
    HAL_Delay(10U);

#ifdef DEBUG
    if (!ok)
    {
        LOG_WARN("[JOINT_INIT] Position read failed\n");
    }
#endif

    jointDxl.setGoalPositionEpcm(cur_1LR);
    // jointMot2.setGoalPositionEpcm(cur_2);
    HAL_Delay(10U);

    // Initialize starting home positions
    if (ok)
    {
        jointPos0Mot1Lr[0] = cur_1LR[0];
        jointPos0Mot1Lr[1] = cur_1LR[1];
        // jointPos0Mot2 = cur_2;
    }
    else
    {
        LOG_WARN("[JOINT_INIT] Failed to read current positions, using zero\n");
        jointPos0Mot1Lr[0] = 0;
        jointPos0Mot1Lr[1] = 0;
        // jointPos0Mot2 = 0;
    }

    LOG_INFO("[JOINT_INIT] Joint DXL initialised\n");
}
#endif // MODC_JOINT

#ifdef MODC_CABLE_ROL
/**
 * Initialise the cable roll Dynamixel motor on USART2.
 * Uses Extended Position Control (mode 4) for smooth multi-turn positioning.
 */
static void DXL_CABLE_ROL_INIT(void)
{
    cableRolMotor.setTorqueEnable(false);
    HAL_Delay(10U);

    cableRolMotor.setStatusReturnLevel(2U);
    HAL_Delay(10U);

    // Use Current-based Position Control (mode 5) for compliant behavior
    // The motor holds position but can be back-driven when external force exceeds current limit
    cableRolMotor.setOperatingMode(5U);
    HAL_Delay(10U);

    // Set profile limits for smooth motion
    cableRolMotor.setProfileVelocity(CABLE_ROL_PROFILE_VELOCITY);
    cableRolMotor.setProfileAcceleration(CABLE_ROL_PROFILE_ACCELERATION);
    HAL_Delay(10U);

    // Read current position as home reference (do NOT move to any position)
    int32_t curPos = 0;
    bool ok = cableRolMotor.getPresentPosition(curPos) == 0;

    if (!ok)
    {
        LOG_WARN("[CABLE_ROL_INIT] Position read failed — torque not enabled\n");
        return;
    }

    // Home = current position on startup (cable stays where it is)
    cableRolPos0 = curPos;
    cableRolPos = curPos;
    cableRolOldPos = curPos;

    // Set goal to current position (no movement) and enable torque
    cableRolMotor.setGoalPositionEpcm(curPos);
    HAL_Delay(10U);
    cableRolMotor.setTorqueEnable(true);

    cableRolActive = true;
    cableRolCtrlMs = HAL_GetTick();

    // Set initial current limit — this controls how hard the motor holds position
    // Lower = softer, easier to back-drive. Higher = stiffer, holds position better.
    cableRolMotor.setGoalCurrent(CABLE_ROL_HOLD_CURRENT);

    LOG_INFO("[CABLE_ROL_INIT] Cable roll DXL initialised (home=current=%d, NOT moving)\n", curPos);
}

/**
 * Active compliance control for cable roll.
 *
 * Reads the present load (tension) from the Dynamixel and adjusts the goal
 * position to maintain target tension. If tension is too high (cable pulled),
 * the motor releases more cable. If tension is too low (cable slack), the
 * motor retracts the cable.
 *
 * This is a P-controller on load error that adjusts position, similar to the
 * beak gripper control but adapted for continuous cable management.
 *
 * @param now HAL_GetTick() snapshot from the current loop iteration.
 */
static void tickCableRolCompliance(uint32_t now)
{
    if (!cableRolActive || !cableRolCompliance)
    {
        return;
    }

    if ((now - cableRolCtrlMs) < CABLE_ROL_CTRL_MS)
    {
        return;
    }
    cableRolCtrlMs = now;

    // Read present current (tension proxy) and actual position
    int16_t presentCurrent = 0;
    cableRolMotor.getCurrentLoad(presentCurrent);
    int16_t absCurrent = (int16_t)abs(presentCurrent);

    int32_t actualPos = 0;
    cableRolMotor.getPresentPosition(actualPos);

    // Position deviation: how far the motor has been pushed from its goal
    // posDev > 0: motor was pushed in retract direction (cable pulled tighter)
    // posDev < 0: motor was pushed in release direction (cable went slack)
    int32_t posDev = actualPos - cableRolPos;

    // Strategy: the goal should "follow" the actual position when an external
    // force is applied. This is what makes the motor feel compliant.
    //
    // If you pull the cable, actualPos increases → we move goal to follow → motor releases
    // If cable goes slack, actualPos decreases → we move goal to follow → motor retracts
    //
    // The current feedback adds a bias: if current is below target, retract more;
    // if current is above target, release more.

    // Position following (primary): makes the motor comply with external forces
    // KP_POS determines how quickly the goal follows the actual position
    int32_t posAdjustment = (int32_t)(CABLE_ROL_KP_POS * (float)posDev);

    // Current bias (secondary): maintain target tension
    int16_t currentError = cableRolTargetCurrent - absCurrent;
    int32_t currentAdjustment = (int32_t)(CABLE_ROL_KP * (float)currentError);

    // Combined: position following is primary, current bias is secondary
    int32_t adjustment = posAdjustment + currentAdjustment;

    // Clamp adjustment per step for smooth motion
    if (adjustment > CABLE_ROL_MAX_ADJUST)
    {
        adjustment = CABLE_ROL_MAX_ADJUST;
    }
    if (adjustment < -CABLE_ROL_MAX_ADJUST)
    {
        adjustment = -CABLE_ROL_MAX_ADJUST;
    }

    // Apply adjustment to goal position
    int32_t newPos = cableRolPos + adjustment;

    cableRolPos = newPos;
    cableRolMotor.setGoalPositionEpcm(cableRolPos);
    cableRolOldPos = cableRolPos;
    LOG_DEBUG("[CableRol] Compliance: cur=%d posDev=%d adj=%d pos=%d\n", absCurrent, posDev, adjustment, cableRolPos);

    // Safety: check hardware error
    uint8_t hwErr = 0U;
    cableRolMotor.getHardwareErrorStatus(hwErr);
    if (hwErr != 0U)
    {
        cableRolCompliance = false;
        LOG_WARN("[CableRol] HW error 0x%02X -> compliance disabled\n", hwErr);
    }
}
#endif // MODC_CABLE_ROL

/**
 * Send telemetry CAN frames at DT_TEL cadence.
 */
static void sendFeedback(void)
{
    // --- Traction (all modules) ---
    float speedFb[2] = {0.0f, 0.0f};
    dxlTraction.getPresentVelocityRpm(speedFb);
    uint8_t tractionFrame[8];
    memcpy(&tractionFrame[0], &speedFb[0], 4U); // [0] = right (traction_ids[0] = 212)
    memcpy(&tractionFrame[4], &speedFb[1], 4U); // [1] = left  (traction_ids[1] = 114)
    canW.sendMessage(MOTOR_FEEDBACK, tractionFrame, 8U);

    uint8_t errTraction[2] = {0U, 0U};
    motRight.getHardwareErrorStatus(errTraction[0]);
    motLeft.getHardwareErrorStatus(errTraction[1]);
    canW.sendMessage(MOTOR_TRACTION_ERROR_STATUS, errTraction, 2U);

#ifdef MODC_YAW
    float yawAngle = encoderYaw.readAngle();
    canW.sendMessage(JOINT_YAW_FEEDBACK, &yawAngle, 4U);
    LOG_DEBUG("[Yaw] Angle: %.2f deg\n", yawAngle);
#endif

#ifdef MODC_ARM
    static constexpr float RPM_TO_RADS = 2.0f * 3.14159265f / 60.0f;

    // Unified arm velocity feedback: J1a, J1b, J2, J3, J4, J5.
    float armVelocityRpm[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    armMotionSync.getPresentVelocityRpm(armVelocityRpm);
    float armVelocity[6];
    for (uint8_t i = 0U; i < 6U; ++i)
    {
        armVelocity[i] = armVelocityRpm[i] * RPM_TO_RADS;
    }
    armVelocity[4] = -armVelocity[4];
    armVelocity[5] = -armVelocity[5];
    canW.sendMessage(ARM_VELOCITY_FEEDBACK, armVelocity, sizeof(armVelocity));

    // Hardware error status
    uint8_t errArm[7] = {0U, 0U, 0U, 0U, 0U, 0U, 0U};
    armMot1a.getHardwareErrorStatus(errArm[0]);
    armMot1b.getHardwareErrorStatus(errArm[1]);
    armMot2.getHardwareErrorStatus(errArm[2]);
    armMot3.getHardwareErrorStatus(errArm[3]);
    armMot4.getHardwareErrorStatus(errArm[4]);
    armMot5.getHardwareErrorStatus(errArm[5]);
    armMot6.getHardwareErrorStatus(errArm[6]);
    canW.sendMessage(MOTOR_ARM_ERROR_STATUS, errArm, 7U);
#endif // MODC_ARM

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

#ifdef MODC_JOINT
    int32_t jointPosf1a1b[2];
    jointDxl.getPresentPosition(jointPosf1a1b);
    float jointTheta =
        ((float)((jointPosf1a1b[0] - jointPos0Mot1Lr[0]) + (jointPosf1a1b[1] - jointPos0Mot1Lr[1])) / 2.0f) *
        DXL_TO_RAD;
    float jointPhi =
        ((float)((jointPosf1a1b[0] - jointPos0Mot1Lr[0]) - (jointPosf1a1b[1] - jointPos0Mot1Lr[1])) / 2.0f) *
        DXL_TO_RAD;
    float joint1a1bFb[2] = {jointTheta, jointPhi};
    canW.sendMessage(JOINT_PITCH_1A1B_FEEDBACK, joint1a1bFb, 8U);

    int32_t jointPosf2;
    jointMot2.getPresentPosition(jointPosf2);
    float joint_posf_2_rad = (float)(jointPosf2 - jointPos0Mot2) * DXL_TO_RAD;
    canW.sendMessage(JOINT_ROLL_2_FEEDBACK, &joint_posf_2_rad, 4U);
#endif // MODC_JOINT

#ifdef MODC_CABLE_ROL
    // Cable roll feedback (position + load)
    if (cableRolActive)
    {
        int32_t cableRolPosFb = 0;
        cableRolMotor.getPresentPosition(cableRolPosFb);
        float cableRolPosRad = (float)(cableRolPosFb - cableRolPos0) * DXL_TO_RAD;
        canW.sendMessage(CABLE_ROL_FEEDBACK, &cableRolPosRad, 4U);

        int16_t cableRolCurrent = 0;
        cableRolMotor.getCurrentLoad(cableRolCurrent);
        canW.sendMessage(CABLE_ROL_LOAD_FEEDBACK, &cableRolCurrent, 2U);

        LOG_DEBUG("[CableRol] Pos: %.2f rad (%d DXL) Cur: %d\n", cableRolPosRad, cableRolPosFb, cableRolCurrent);
    }
#endif // MODC_CABLE_ROL

    // Battery voltage — all modules, low frequency (0.2 Hz)
    {
        static uint32_t lastBatCan = 0U;
        uint32_t now = HAL_GetTick();
        if (now - lastBatCan >= DT_BAT_CAN)
        {
            lastBatCan = now;
            float vbat = battery.readVoltage();
            canW.sendMessage(BATTERY_VOLTAGE, &vbat, 4U);
        }
    }

#ifdef MODC_EFUSE
    {
        uint8_t efuseFrame[8] = {0U};
        uint16_t curr1Scaled = static_cast<uint16_t>(efuse1Current * 100.0f); // 10 mA resolution
        uint16_t curr2Scaled = static_cast<uint16_t>(efuse2Current * 100.0f);

        memcpy(&efuseFrame[0], &curr1Scaled, 2U);
        memcpy(&efuseFrame[2], &curr2Scaled, 2U);
        efuseFrame[4] = efuseFaultMask;

        canW.sendMessage(EFUSE_STATUS, efuseFrame, 8U);
        efuseFaultMask = 0U;
    }
#endif
}

/**
 * Dispatch incoming CAN setpoint message. Populated fully in Issue #11.
 * @param msgId     CAN message type identifier (bits[23:16] of extended ID).
 * @param msgData   CAN-FD payload.
 */
static void handleSetpoint(uint8_t msgId, const uint8_t* msgData)
{
    switch (msgId)
    {
        // Traction motors — all modules
        case MOTOR_SETPOINT:
        {
            // Payload layout: bytes[0:3]=right RPM, bytes[4:7]=left RPM.
            // speeds_dxl[0]=left, speeds_dxl[1]=right (matches traction sync-write order).
            memcpy(&speedsDxl[0], msgData, 4);     // right → index 0 → motor 212
            memcpy(&speedsDxl[1], msgData + 4, 4); // left  → index 1 → motor 114

            float coeff =
                ((speedsDxl[0] + speedsDxl[1]) < 0.0f) ? TRACTION_VELOCITY_COEFF_REV : TRACTION_VELOCITY_COEFF;
            speedsDxl[0] *= coeff;
            speedsDxl[1] *= coeff;

            float goal[2] = {speedsDxl[0], speedsDxl[1]};
            dxlTraction.setGoalVelocityRpm(goal);
            LOG_DEBUG("[CAN] MOTOR_SETPOINT: L=%.1f R=%.1f RPM\n", speedsDxl[0], speedsDxl[1]);
            break;
        }

#ifdef MODC_ARM // Robotic arm — MODC_ARM modules only (J1a, J1b, J2, J3, J4, J5 = velocity control, J6 beak = position control)
        case ARM_VELOCITY_SETPOINT:
        {
            float jointVelocity[6];
            memcpy(jointVelocity, msgData, sizeof(jointVelocity));

            // The first two values are the differential base joints. Convert
            // them to the two physical motor velocities before the sync write.
            float armVelocityRpm[6] = {-(jointVelocity[0] + jointVelocity[1]) / DXL_RPM_TO_RAD_S,
                                       (jointVelocity[0] - jointVelocity[1]) / DXL_RPM_TO_RAD_S,
                                       jointVelocity[2] / DXL_RPM_TO_RAD_S,
                                       jointVelocity[3] / DXL_RPM_TO_RAD_S,
                                       -jointVelocity[4] / DXL_RPM_TO_RAD_S,
                                       -jointVelocity[5] / DXL_RPM_TO_RAD_S};
            armMotionSync.setGoalVelocityRpm(armVelocityRpm);
            break;
        }

        case ARM_ROLL_6_SETPOINT:
        {
            int32_t cmd;
            memcpy(&cmd, msgData, 4);
            LOG_INFO("[CAN] BEAK cmd=%d (0x%02X)\n", cmd, msgData[0]);
            int32_t posBefore = 0;
            armMot6.getPresentPosition(posBefore);
            LOG_INFO("[beak] posBefore=%d goal=%d\n", posBefore, (cmd == 1) ? BEAK_POS_OPEN : BEAK_POS_CLOSE);
            if (cmd == 0)
            {
                // Close/grip command
                armMot6.setGoalPWM(BEAK_FULL_PWM);
                armMot6.setGoalPositionEpcm(BEAK_POS_CLOSE);
                beakMotionStartMs = HAL_GetTick();
                beakState = BeakState::GRIPPING;
                LOG_INFO("[CAN] BEAK_CLOSE → GRIPPING\n");
            }
            else if (cmd == 1)
            {
                // Open command — always works from any state
                armMot6.setGoalPWM(BEAK_FULL_PWM);
                armMot6.setGoalPositionEpcm(BEAK_POS_OPEN);
                beakMotionStartMs = HAL_GetTick();
                beakState = BeakState::OPENING;
                LOG_INFO("[CAN] BEAK_OPEN → OPENING\n");
            }
            int32_t posAfter = 0;
            armMot6.getPresentPosition(posAfter);
            LOG_INFO("[beak] posAfter=%d\n", posAfter);
            break;
        }

        case RESET_ARM:
        {
            // Home arm to calibrated positions (blocking)
            homeArm();
            LOG_INFO("[CAN] RESET_ARM: homing complete\n");
            break;
        }

        case REBOOT_ARM:
        {
            armMot1a.reboot();
            armMot1b.reboot();
            armMot2.reboot();
            armMot3.reboot();
            armMot4.reboot();
            armMot5.reboot();
            armMot6.reboot();
            HAL_Delay(2000U); // Wait for motors to come back online (~1.5 s typical)
            // Note: session-only SET_HOME is discarded here; loadHomePositions() inside
            // DXL_ARM_INIT() restores the last Flash-persisted home (or compiled defaults).
            dxlArmInit();
            beakState = BeakState::IDLE;
            LOG_INFO("[CAN] REBOOT_ARM: all arm motors rebooted and reinitialised\n");
            break;
        }

        case SET_HOME:
        {
            // msgData[0]: 0 = session only, 1 = persist to Flash
            armBaseSync.getPresentPosition(armPos0Mot1Lr);
            armMot2.getPresentPosition(armPos0Mot2);
            armMot3.getPresentPosition(armPos0Mot3);
            armMot4.getPresentPosition(armPos0Mot4);
            armMot5.getPresentPosition(armPos0Mot5);
            armMot6.getPresentPosition(armPos0Mot6);

            if (msgData[0] == 1U)
            {
                (void)saveHomePositions();
            }
            else
            {
                LOG_INFO("[CAN] SET_HOME: session home updated\n");
            }
            break;
        }
#endif // MODC_ARM

#ifdef MODC_CABLE_ROL
        case SET_HOME:
        {
            // For cable roll: set current position as home (cable shortest = 0 rad)
            // msgData[0]: 0 = session only, 1 = persist to Flash
            int32_t curPos = 0;
            cableRolMotor.getPresentPosition(curPos);
            cableRolPos0 = curPos;

            // Reset setpoint to home (0 rad from home)
            cableRolPos = curPos;
            cableRolOldPos = curPos;
            cableRolMotor.setGoalPositionEpcm(curPos);

            if (msgData[0] == 1U)
            {
                // Save cable roll home to Flash (reuse same Flash page, different offset)
                HAL_FLASH_Unlock();
                FLASH_EraseInitTypeDef eraseInit;
                eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
                eraseInit.Banks = HOME_FLASH_BANK;
                eraseInit.Page = HOME_FLASH_PAGE_NUM;
                eraseInit.NbPages = 1U;
                uint32_t pageError = 0U;
                if (HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK)
                {
                    HAL_FLASH_Lock();
                    LOG_WARN("[Flash] Cable roll home erase failed\n");
                }
                else
                {
                    uint64_t dword = static_cast<uint64_t>(static_cast<uint32_t>(curPos)) |
                                     (static_cast<uint64_t>(HOME_FLASH_MAGIC) << 32U);
                    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, HOME_FLASH_PAGE_ADDR + 32U, dword) == HAL_OK)
                    {
                        LOG_INFO("[Flash] Cable roll home saved: %d\n", curPos);
                    }
                    else
                    {
                        LOG_WARN("[Flash] Cable roll home write failed\n");
                    }
                }
                HAL_FLASH_Lock();
            }
            LOG_INFO("[CAN] SET_HOME: cable roll home set to %d (session=%u)\n", curPos, msgData[0]);
            break;
        }
#endif // MODC_CABLE_ROL

#ifdef MODC_JOINT // Inter-module joint — MODC_JOINT modules only
        case JOINT_PITCH_1A1B_SETPOINT:
        {
            float theta, phi;
            memcpy(&theta, msgData, 4);
            memcpy(&phi, msgData + 4, 4);

            jointPosMot1Lr[0] = (int32_t)((theta * RAD_TO_DXL) + (phi * RAD_TO_DXL)) + jointPos0Mot1Lr[0];
            jointPosMot1Lr[1] = (int32_t)((theta * RAD_TO_DXL) - (phi * RAD_TO_DXL)) + jointPos0Mot1Lr[1];

            jointDxl.setGoalPositionEpcm(jointPosMot1Lr);
            jointOldPosMot1Lr[0] = jointPosMot1Lr[0];
            jointOldPosMot1Lr[1] = jointPosMot1Lr[1];
            break;
        }

        case JOINT_ROLL_2_SETPOINT:
        {
            float val;
            memcpy(&val, msgData, 4);
            jointPosMot2 = jointPos0Mot2 + (int32_t)(val * RAD_TO_DXL);
            jointMot2.setGoalPositionEpcm(jointPosMot2);
            break;
        }
#endif // MODC_JOINT

#ifdef MODC_CABLE_ROL // Cable roll — MOD3 only
        case CABLE_ROL_SETPOINT:
        {
            float positionRad;
            memcpy(&positionRad, msgData, 4);
            int32_t goalPos = cableRolPos0 + (int32_t)(positionRad * CABLE_ROL_RAD_TO_DXL);

            cableRolPos = goalPos;
            cableRolMotor.setGoalPositionEpcm(cableRolPos);
            cableRolOldPos = cableRolPos;
            LOG_DEBUG("[CAN] CABLE_ROL_SETPOINT: %.2f rad (%d DXL)\n", positionRad, cableRolPos);
            // Position command disables compliance (user takes manual control)
            cableRolCompliance = false;
            break;
        }

        case CABLE_ROL_COMPLIANCE_CTRL:
        {
            // msgData[0]: 0 = disable, 1 = enable
            // msgData[1:2]: target current (int16, little-endian) — proxy for desired tension
            uint8_t enable = msgData[0];
            int16_t targetCurrent = (int16_t)((uint16_t)msgData[1] | ((uint16_t)msgData[2] << 8U));

            if (enable && targetCurrent > 0)
            {
                cableRolCompliance = true;
                cableRolTargetCurrent = targetCurrent;
                cableRolCtrlMs = HAL_GetTick();
                LOG_INFO("[CableRol] Compliance ON, target current = %d (~%.0f mA)\n",
                         targetCurrent,
                         (float)targetCurrent * 2.69f);
            }
            else
            {
                cableRolCompliance = false;
                LOG_INFO("[CableRol] Compliance OFF\n");
            }
            break;
        }
#endif // MODC_CABLE_ROL

        // Traction reboot — all modules
        case MOTOR_TRACTION_REBOOT:
            motLeft.reboot();
            motRight.reboot();
            HAL_Delay(2000U); // Wait for motors to come back online (~1.5 s typical)
            dxlTractionInit();
            LOG_INFO("[CAN] MOTOR_TRACTION_REBOOT: traction motors rebooted\n");
            break;

        // Torque enable/disable — all modules
        case TORQUE_ENABLE_DISABLE:
        {
            uint16_t torqueBits;
            memcpy(&torqueBits, msgData, 2U);
            // Bit 0 = right traction, bit 1 = left traction
            motRight.setTorqueEnable((torqueBits & 0x0001U) != 0U);
            motLeft.setTorqueEnable((torqueBits & 0x0002U) != 0U);
#ifdef MODC_ARM
            // Bits 2-8 = arm motors J1a, J1b, J2, J3, J4, J5, J6 (beak)
            armMot1a.setTorqueEnable((torqueBits & 0x0004U) != 0U);
            armMot1b.setTorqueEnable((torqueBits & 0x0008U) != 0U);
            armMot2.setTorqueEnable((torqueBits & 0x0010U) != 0U);
            armMot3.setTorqueEnable((torqueBits & 0x0020U) != 0U);
            armMot4.setTorqueEnable((torqueBits & 0x0040U) != 0U);
            armMot5.setTorqueEnable((torqueBits & 0x0080U) != 0U);
            armMot6.setTorqueEnable((torqueBits & 0x0100U) != 0U);
#endif
#ifdef MODC_JOINT
            // Bits 2-4 = joint motors J1-left, J1-right, J2
            jointMot1L.setTorqueEnable((torqueBits & 0x0004U) != 0U);
            jointMot1R.setTorqueEnable((torqueBits & 0x0008U) != 0U);
            jointMot2.setTorqueEnable((torqueBits & 0x0010U) != 0U);
#endif
#ifdef MODC_CABLE_ROL
            // Bit 5 = cable roll motor
            cableRolMotor.setTorqueEnable((torqueBits & 0x0020U) != 0U);
#endif
            LOG_INFO("[CAN] TORQUE_ENABLE_DISABLE: 0x%04X\n", torqueBits);
            break;
        }

#ifdef MODC_ARM
        // LED HP board brightness — MOD1 only
        case LED_HP_BRIGHTNESS:
        {
            uint8_t brightness;
            memcpy(&brightness, msgData, 1U);
            ledHpSetBrightness(brightness);
            LOG_INFO("[CAN] LED_HP_BRIGHTNESS: %u\n", brightness);
            break;
        }
#endif

        default:
            LOG_DEBUG("[CAN] Unknown msg_id: 0x%02X\n", msgId);
            break;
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
 * @param  hfdcan: FDCAN handle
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
