/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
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
#include "cmsis_os.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

/* Definitions for commsTask */
osThreadId_t commsTaskHandle;
const osThreadAttr_t commsTask_attributes = {
  .name = "commsTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for controlTask */
osThreadId_t controlTaskHandle;
const osThreadAttr_t controlTask_attributes = {
  .name = "controlTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for sensorTask */
osThreadId_t sensorTaskHandle;
const osThreadAttr_t sensorTask_attributes = {
  .name = "sensorTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for statsTask */
osThreadId_t statsTaskHandle;
const osThreadAttr_t statsTask_attributes = {
  .name = "statsTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for rxQueue */
osMessageQueueId_t rxQueueHandle;
const osMessageQueueAttr_t rxQueue_attributes = {
  .name = "rxQueue"
};
/* Definitions for printMutex */
osMutexId_t printMutexHandle;
const osMutexAttr_t printMutex_attributes = {
  .name = "printMutex"
};
/* USER CODE BEGIN PV */
#define NUM_FINGERS 5

// ---- Calibration table: pulse width in microseconds ----
// (keep YOUR tuned thumb value here if you changed it)
//                                          thumb index middle ring pinky
static const uint16_t CAL_OPEN[NUM_FINGERS]   = {  700, 2300, 2300, 2300, 2300 };  // backed off 100 from the stops
static const uint16_t CAL_CLOSED[NUM_FINGERS] = { 2250,  600,  600,  600,  600 };
static const char *NAMES[NUM_FINGERS] = { "thumb", "index", "middle", "ring", "pinky" };

#define MAX_STEP_US      150   // max movement per 20 ms tick (smoothing). Bigger = snappier
#define CONTROL_MS       20    // servo update period
#define LINK_TIMEOUT_MS  500   // no packets for this long -> "link lost"

// Finger state
static uint8_t  g_target_pct[NUM_FINGERS] = { 0, 0, 0, 0, 0 };  // 0 = open, 100 = closed
static uint16_t g_current_us[NUM_FINGERS];                       // where each servo is now
static uint8_t  g_sel = 0;                                       // finger selected by keyboard
static uint8_t  g_print = 1;                                     // keyboard status needs printing

// ---- USB bytes now go into the FreeRTOS queue rxQueue (replaces the ring buffer) ----
static volatile uint32_t rx_overflows = 0; // bytes dropped because the queue was full

// ---- Packet stats ----
static uint32_t pkt_good = 0, pkt_bad = 0;
static uint32_t last_pkt_ms = 0;
static uint8_t  link_up = 0;

// ---- INA219 current sensor (I2C) ----
#define INA219_ADDR      (0x40 << 1)   // 7-bit address 0x40, shifted for HAL
#define INA_REG_CONFIG   0x00
#define INA_REG_SHUNT    0x01
#define INA_REG_BUS      0x02
#define INA_REG_CURRENT  0x04
#define INA_REG_CALIB    0x05
// Config: 16 V range, +/-320 mV shunt range (PGA /8), 12-bit with 8-sample averaging
// for both bus and shunt, continuous shunt + bus conversions.
#define INA_CONFIG_VALUE 0x1DDF
// Calibration: Current_LSB = 0.1 mA, Rshunt = 0.1 ohm
//   CAL = 0.04096 / (0.0001 A * 0.1 ohm) = 4096
#define INA_CALIB_VALUE  4096
#define INA_READ_MS      50            // read the sensor every 50 ms

static uint8_t  ina_ok = 0;            // 1 if the sensor answered at startup
static uint32_t ina_errors = 0;
static float    g_current_mA = 0;      // latest servo current (mA)
static float    g_bus_V = 0;           // servo supply voltage after the shunt (V)
static float    g_peak_mA = 0;         // highest current since the last printout

// ---- Grip detection (milestone 5) ----
// The INA219 only sees TOTAL current, so: when the fingers have stopped moving but the
// current stays high, something is pushing. Back off one closing finger at a time and
// watch the current. If it drops, that finger is touching the object -> hold it there.
#define NO_LIMIT          255
#define SETTLE_US         30     // a step smaller than this doesn't count as "moving"
#define SETTLE_MS         250    // fingers must be still this long before checking
#define STALL_MARGIN_mA   150    // current above the idle baseline that counts as straining
#define STALL_MS          100    // ...and it must stay high this long
#define PROBE_BACKOFF_PCT 8      // how far to back a finger off when testing it
#define PROBE_WAIT_MS     300    // wait this long after backing off before measuring
#define PROBE_DROP_mA     40     // current drop that means "this finger was pushing"
#define GRIP_MIN_PCT      30     // only fingers at least this closed can be gripping
#define RELEASE_PCT       10     // open this far past the hold point to release
#define SERVO_POWER_MIN_V 4.0f   // below this, servo power is off -> don't run grip logic
#define IDLE_MIN_mA       30.0f  // sane limits for the learned idle current
#define IDLE_MAX_mA       400.0f

enum { GRIP_WATCH, GRIP_PROBING };
static uint8_t  grip_enabled = 1;
static uint8_t  grip_state = GRIP_WATCH;
static uint8_t  g_limit[NUM_FINGERS] = { NO_LIMIT, NO_LIMIT, NO_LIMIT, NO_LIMIT, NO_LIMIT };
static float    idle_mA = 120.0f;      // learned "nothing is straining" current
static uint32_t last_move_ms = 0;
static uint32_t stall_start_ms = 0;
static int8_t   probe_finger = -1;
static uint8_t  probe_saved_limit = NO_LIMIT;
static float    probe_before_mA = 0;
static uint32_t probe_t0 = 0;
static uint8_t  probe_found = 0;       // did this pass find a gripping finger?
static uint8_t  verbose = 0;           // 'v': print the current every 50 ms
static uint32_t power_on_ms = 0;       // when servo power last came on
#define POWER_UP_GRACE_MS 1500         // after servo power comes on, ignore current this long
static volatile uint8_t grip_toggle_req = 0;  // 'g' pressed: control task does the toggle
#define STATS_MS          1000

extern USBD_HandleTypeDef hUsbDeviceFS;   // to check the USB is connected before printing

// ===================== Serial bridge mode =====================
// BRIDGE_MODE 1: the Feather becomes a USB <-> serial adapter (USB-to-TTL cable).
//   Mac USB  <->  Feather  <->  USART3 (TX pin = PB10, RX pin = PB11)  <->  Jetson debug UART
//   All the normal hand messages are switched off so only the Jetson's text comes through.
// BRIDGE_MODE 0: normal hand-mime firmware (default).
#define BRIDGE_MODE   0
#define BRIDGE_BAUD   115200        // Jetson debug console speed
#define BR_RX_SIZE    4096          // bytes from the Jetson waiting to go to the Mac
#define BR_TX_SIZE    256           // bytes from the Mac waiting to go to the Jetson
static volatile uint8_t  br_rx[BR_RX_SIZE];
static volatile uint16_t br_rx_head = 0, br_rx_tail = 0;   // ISR writes head, task reads tail
static volatile uint8_t  br_tx[BR_TX_SIZE];
static volatile uint16_t br_tx_head = 0, br_tx_tail = 0;   // USB ISR writes head, UART ISR reads tail
static volatile uint32_t br_drops = 0;                     // bytes lost because a buffer was full
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);
static void MX_I2C1_Init(void);
void StartCommsTask(void *argument);
void StartControlTask(void *argument);
void StartSensorTask(void *argument);
void StartStatsTask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// ===================== Servo output =====================

// Send a pulse width (in microseconds) to one finger
static void servo_write(uint8_t i, uint16_t us)
{
  switch (i) {
    case 0: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, us); break; // servo 1 thumb,  pin 5
    case 1: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, us); break; // servo 2 index,  pin 6
    case 2: __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, us); break; // servo 3 middle, pin 9
    case 3: __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, us); break; // servo 4 ring,   pin 10
    case 4: __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, us); break; // servo 5 pinky,  SCK
  }
}

// Convert 0-100 % into a pulse width using the calibration table
static uint16_t pct_to_us(uint8_t i, uint8_t pct)
{
  int32_t open   = CAL_OPEN[i];
  int32_t closed = CAL_CLOSED[i];
  return (uint16_t)(open + (closed - open) * (int32_t)pct / 100);
}

// ===================== Serial output =====================

// Print over USB. Several tasks print, so the mutex makes them take turns.
// (If the mutex is busy for more than 20 ms the message is dropped, so a task is
//  never stuck for long waiting to print.)
static void say(const char *s)
{
#if BRIDGE_MODE
  (void)s; return;   // bridge mode: only the Jetson's text goes to the Mac
#endif
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;   // nobody listening yet
  if (osMutexAcquire(printMutexHandle, 20) != osOK) return;
  for (int tries = 0; tries < 20; tries++) {
    if (CDC_Transmit_FS((uint8_t *)s, (uint16_t)strlen(s)) != USBD_BUSY) break;
    osDelay(1);   // let other tasks run while the USB finishes the previous message
  }
  osMutexRelease(printMutexHandle);
}

// ===================== INA219 driver =====================

static HAL_StatusTypeDef ina_write(uint8_t reg, uint16_t value)
{
  uint8_t buf[2] = { (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };   // MSB first
  return HAL_I2C_Mem_Write(&hi2c1, INA219_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, 2, 10);
}

static HAL_StatusTypeDef ina_read(uint8_t reg, uint16_t *value)
{
  uint8_t buf[2];
  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, INA219_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, 2, 10);
  if (st == HAL_OK) *value = (uint16_t)((buf[0] << 8) | buf[1]);
  return st;
}

static void ina_init(void)
{
  if (HAL_I2C_IsDeviceReady(&hi2c1, INA219_ADDR, 3, 20) != HAL_OK) {
    ina_ok = 0;
    return;
  }
  ina_ok = (ina_write(INA_REG_CONFIG, INA_CONFIG_VALUE) == HAL_OK) &&
           (ina_write(INA_REG_CALIB,  INA_CALIB_VALUE)  == HAL_OK);
}

// Read current and bus voltage. Returns 1 on success.
static int ina_update(void)
{
  uint16_t raw_cur, raw_bus;
  // Re-write calibration each time (the chip forgets it if its supply glitches)
  if (ina_write(INA_REG_CALIB, INA_CALIB_VALUE) != HAL_OK) return 0;
  if (ina_read(INA_REG_CURRENT, &raw_cur) != HAL_OK)       return 0;
  if (ina_read(INA_REG_BUS, &raw_bus) != HAL_OK)           return 0;

  float mA = (int16_t)raw_cur * 0.1f;           // signed, 0.1 mA per bit
  g_bus_V  = (raw_bus >> 3) * 0.004f;           // bits 15..3, 4 mV per bit
  g_current_mA = 0.7f * g_current_mA + 0.3f * mA;   // light smoothing
  if (mA > g_peak_mA) g_peak_mA = mA;
  return 1;
}

// ===================== Grip detection =====================

// The finger's target, limited by its grip hold point (if it has one)
static uint8_t eff_pct(uint8_t i)
{
  uint8_t t = g_target_pct[i];
  if (g_limit[i] != NO_LIMIT && t > g_limit[i]) t = g_limit[i];
  return t;
}

static void grip_clear_all(void)
{
  for (uint8_t i = 0; i < NUM_FINGERS; i++) g_limit[i] = NO_LIMIT;
  grip_state = GRIP_WATCH;
  stall_start_ms = 0;
}

// Start testing the next closed finger after probe_finger. If none left, end the pass.
static void grip_next_candidate(uint32_t now)
{
  for (int8_t i = probe_finger + 1; i < NUM_FINGERS; i++) {
    uint8_t e = eff_pct(i);
    if (e < GRIP_MIN_PCT) continue;
    probe_finger      = i;
    probe_saved_limit = g_limit[i];
    probe_before_mA   = g_current_mA;
    g_limit[i]        = (e > PROBE_BACKOFF_PCT) ? (uint8_t)(e - PROBE_BACKOFF_PCT) : 0;
    probe_t0          = now;
    grip_state        = GRIP_PROBING;
    return;
  }
  // Pass finished
  if (!probe_found) {
    // Nothing responded: accept the current level as the new idle baseline
    // (stops it from probing forever)
    idle_mA = g_current_mA;
    if (idle_mA > IDLE_MAX_mA) idle_mA = IDLE_MAX_mA;
  }
  grip_state     = GRIP_WATCH;
  stall_start_ms = 0;
  last_move_ms   = now;   // wait for things to settle again before re-checking
}

// Called every control tick (20 ms)
static void grip_update(uint32_t now)
{
  if (!grip_enabled || !ina_ok) return;

  // Servo power off (bench output off)? Then there's nothing to measure:
  // forget holds, don't learn, and wait for things to settle once power returns.
  if (g_bus_V < SERVO_POWER_MIN_V) {
    for (uint8_t i = 0; i < NUM_FINGERS; i++) g_limit[i] = NO_LIMIT;
    grip_state     = GRIP_WATCH;
    stall_start_ms = 0;
    last_move_ms   = now;
    power_on_ms    = now;
    return;
  }
  // Just powered on: the servos are physically jumping to position, which the
  // firmware can't see. Give them time before trusting the current.
  if (now - power_on_ms < POWER_UP_GRACE_MS) {
    stall_start_ms = 0;
    last_move_ms   = now;
    return;
  }

  // Release a hold when you open that finger past its hold point
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    if (g_limit[i] != NO_LIMIT && grip_state == GRIP_WATCH &&
        (int)g_target_pct[i] + RELEASE_PCT < (int)g_limit[i]) {
      g_limit[i] = NO_LIMIT;
      char msg[48];
      snprintf(msg, sizeof msg, "grip: released %s\r\n", NAMES[i]);
      say(msg);
    }
  }

  int settled = (now - last_move_ms) >= SETTLE_MS;

  if (grip_state == GRIP_WATCH) {
    // Learn the idle current while everything is still and nothing is straining
    if (settled && g_current_mA < idle_mA + STALL_MARGIN_mA / 2) {
      idle_mA = 0.98f * idle_mA + 0.02f * g_current_mA;
      if (idle_mA < IDLE_MIN_mA) idle_mA = IDLE_MIN_mA;
    }

    if (settled && g_current_mA > idle_mA + STALL_MARGIN_mA) {
      if (stall_start_ms == 0) {
        stall_start_ms = now;
      } else if (now - stall_start_ms >= STALL_MS) {
        char msg[64];
        snprintf(msg, sizeof msg, "grip: straining (%d mA, idle %d) - probing\r\n",
                 (int)g_current_mA, (int)idle_mA);
        say(msg);
        probe_finger = -1;
        probe_found  = 0;
        grip_next_candidate(now);
      }
    } else {
      stall_start_ms = 0;
    }
  } else { // GRIP_PROBING
    if (now - probe_t0 >= PROBE_WAIT_MS) {
      float drop = probe_before_mA - g_current_mA;
      char msg[64];
      if (drop >= PROBE_DROP_mA) {
        probe_found = 1;   // keep the backed-off hold point
        snprintf(msg, sizeof msg, "grip: %s touching -> holding at %u%% (-%d mA)\r\n",
                 NAMES[probe_finger], (unsigned)g_limit[probe_finger], (int)drop);
        say(msg);
      } else {
        g_limit[probe_finger] = probe_saved_limit;   // not this one: put it back
      }
      grip_next_candidate(now);
    }
  }
}

#if BRIDGE_MODE
// ===================== Serial bridge (USART3, register level) =====================
// Set up USART3 by writing its registers directly (no CubeMX needed for this).
static void bridge_uart_init(void)
{
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_USART3_CLK_ENABLE();

  // PB10 = TX, PB11 = RX, both in "alternate function 7" = USART3
  GPIO_InitTypeDef g = {0};
  g.Pin       = GPIO_PIN_10 | GPIO_PIN_11;
  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_PULLUP;               // idle-high line, keeps RX quiet when unplugged
  g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOB, &g);

  USART3->CR1 = 0;                          // off while configuring
  USART3->CR2 = 0;                          // 1 stop bit
  USART3->CR3 = 0;                          // no flow control
  // Baud rate register = clock / baud (APB1 = 42 MHz -> 365 -> 115068 baud, 0.1% off)
  USART3->BRR = (uint16_t)((HAL_RCC_GetPCLK1Freq() + BRIDGE_BAUD / 2) / BRIDGE_BAUD);
  // Enable transmitter, receiver, "byte received" interrupt, then the USART itself
  USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;

  HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
}

// USART3 interrupt: runs every time a byte arrives from the Jetson, or the
// transmitter is ready for the next byte going to the Jetson.
void USART3_IRQHandler(void)
{
  uint32_t sr = USART3->SR;

  if (sr & (USART_SR_RXNE | USART_SR_ORE)) {          // a byte arrived (or overran)
    uint8_t b = (uint8_t)USART3->DR;                   // reading DR clears the flags
    uint16_t next = (uint16_t)((br_rx_head + 1) % BR_RX_SIZE);
    if (next != br_rx_tail) { br_rx[br_rx_head] = b; br_rx_head = next; }
    else br_drops++;
  }

  if ((USART3->CR1 & USART_CR1_TXEIE) && (sr & USART_SR_TXE)) {   // ready to send
    __disable_irq();                                   // so the USB ISR can't sneak in between
    if (br_tx_tail != br_tx_head) {
      USART3->DR = br_tx[br_tx_tail];
      br_tx_tail = (uint16_t)((br_tx_tail + 1) % BR_TX_SIZE);
    } else {
      USART3->CR1 &= ~USART_CR1_TXEIE;                 // nothing left: stop TX interrupts
    }
    __enable_irq();
  }
}

// Bytes typed on the Mac -> queue them for the Jetson (called from the USB interrupt)
static void bridge_from_usb(const uint8_t *buf, uint32_t len)
{
  for (uint32_t k = 0; k < len; k++) {
    uint16_t next = (uint16_t)((br_tx_head + 1) % BR_TX_SIZE);
    if (next == br_tx_tail) { br_drops++; continue; }
    br_tx[br_tx_head] = buf[k];
    br_tx_head = next;
  }
  USART3->CR1 |= USART_CR1_TXEIE;   // start (or keep) sending
}

// Runs inside commsTask forever in bridge mode: Jetson bytes -> USB -> Mac
static void bridge_loop(void)
{
  static uint8_t out[63];   // < 64 so a full USB packet never needs a zero-length packet
  uint32_t last_blink = HAL_GetTick();
  for (;;) {
    osDelay(1);
    uint32_t now = HAL_GetTick();
    if (now - last_blink >= 250) {           // steady 2 Hz blink = bridge mode
      last_blink = now;
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) continue;
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == NULL || hcdc->TxState != 0) continue;   // previous USB send still going

    uint16_t n = 0;
    while (n < sizeof out && br_rx_tail != br_rx_head) {
      out[n++] = br_rx[br_rx_tail];
      br_rx_tail = (uint16_t)((br_rx_tail + 1) % BR_RX_SIZE);
    }
    if (n) CDC_Transmit_FS(out, n);
  }
}

#endif /* BRIDGE_MODE */

// ===================== USB receive -> queue =====================

// Called by the USB code (inside an INTERRUPT) whenever bytes arrive.
// Put them in the FreeRTOS queue with timeout 0 (an interrupt must never wait).
// commsTask is asleep on that queue and wakes up as soon as a byte lands in it.
void on_usb_rx(uint8_t *buf, uint32_t len)
{
#if BRIDGE_MODE
  bridge_from_usb(buf, len);   // bridge mode: everything typed goes to the Jetson
  return;
#endif
  for (uint32_t k = 0; k < len; k++) {
    if (osMessageQueuePut(rxQueueHandle, &buf[k], 0, 0) != osOK) {
      rx_overflows++;   // queue full: drop the byte
    }
  }
}

// ===================== Keyboard commands =====================

static void handle_key(uint8_t c)
{
  if (c >= '1' && c <= '5') {
    g_sel = c - '1';
  } else if (c == '+') {
    g_target_pct[g_sel] = (g_target_pct[g_sel] <= 95) ? g_target_pct[g_sel] + 5 : 100;
  } else if (c == '-') {
    g_target_pct[g_sel] = (g_target_pct[g_sel] >= 5) ? g_target_pct[g_sel] - 5 : 0;
  } else if (c == 'o') {
    for (uint8_t i = 0; i < NUM_FINGERS; i++) g_target_pct[i] = 0;
  } else if (c == 'c') {
    for (uint8_t i = 0; i < NUM_FINGERS; i++) g_target_pct[i] = 100;
  } else if (c == 'v') {
    verbose = !verbose;
    say(verbose ? "verbose current ON (every 50 ms)\r\n" : "verbose current OFF\r\n");
  } else if (c == 'g') {
    grip_toggle_req = 1;   // the control task owns the grip state, so it does the toggle
  } else {
    return;   // ignore anything else (newlines etc.)
  }
  g_print = 1;
}

// ===================== Packet parser (state machine) =====================
// Packet: 0xAA 0x55 p0 p1 p2 p3 p4 checksum   (p = 0..100, checksum = sum mod 256)

#define PKT_DATA_LEN (NUM_FINGERS + 1)   // 5 finger bytes + 1 checksum

static void handle_packet(const uint8_t *d)
{
  uint8_t sum = 0;
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    if (d[i] > 100) { pkt_bad++; return; }          // out of range -> reject
    sum = (uint8_t)(sum + d[i]);
  }
  if (sum != d[NUM_FINGERS]) { pkt_bad++; return; } // checksum mismatch -> reject

  for (uint8_t i = 0; i < NUM_FINGERS; i++) g_target_pct[i] = d[i];
  pkt_good++;
  last_pkt_ms = HAL_GetTick();
  if (!link_up) { link_up = 1; say("link up\r\n"); }
}

static void parse_byte(uint8_t c)
{
  static uint8_t state = 0;              // 0 = waiting for AA, 1 = waiting for 55, 2 = reading data
  static uint8_t data[PKT_DATA_LEN];
  static uint8_t idx = 0;

  switch (state) {
    case 0:
      if (c == 0xAA) state = 1;
      else handle_key(c);                // not a packet: treat as a keyboard command
      break;
    case 1:
      if (c == 0x55)      { state = 2; idx = 0; }
      else if (c == 0xAA) { state = 1; }  // another AA: still waiting for 55
      else                { state = 0; }
      break;
    case 2:
      data[idx++] = c;
      if (idx == PKT_DATA_LEN) { handle_packet(data); state = 0; }
      break;
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {   // start every finger at the middle
    g_current_us[i] = 1500;
    servo_write(i, 1500);
  }
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);    // servo 2
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);    // servo 1
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);    // servo 3
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);    // servo 4
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1); // servo 5 (N channel)
#if BRIDGE_MODE
  bridge_uart_init();                           // USART3 on the TX/RX pins
#endif
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  /* Create the mutex(es) */
  /* creation of printMutex */
  printMutexHandle = osMutexNew(&printMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of rxQueue */
  rxQueueHandle = osMessageQueueNew (256, sizeof(uint8_t), &rxQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of commsTask */
  commsTaskHandle = osThreadNew(StartCommsTask, NULL, &commsTask_attributes);

  /* creation of controlTask */
  controlTaskHandle = osThreadNew(StartControlTask, NULL, &controlTask_attributes);

  /* creation of sensorTask */
  sensorTaskHandle = osThreadNew(StartSensorTask, NULL, &sensorTask_attributes);

  /* creation of statsTask */
  statsTaskHandle = osThreadNew(StartStatsTask, NULL, &statsTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  // The control task must win over everything else so servo motion stays smooth
  osThreadSetPriority(controlTaskHandle, osPriorityAboveNormal);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // Never reached: after osKernelStart() the four tasks below run everything.
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 167;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 19999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 83;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 19999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartCommsTask */
/**
  * @brief  Function implementing the commsTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartCommsTask */
void StartCommsTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 5 */
#if BRIDGE_MODE
  bridge_loop();   // never returns
#endif
  // COMMS TASK: sleeps until USB bytes arrive in rxQueue, parses packets and keys.
  // Also handles the "link lost" check and the LED (blinks fast when the link is up).
  uint32_t last_blink_ms = HAL_GetTick();
  for(;;)
  {
    uint8_t c;
    // Wait up to 20 ms for a byte. Uses no CPU while waiting.
    if (osMessageQueueGet(rxQueueHandle, &c, NULL, 20) == osOK) {
      parse_byte(c);
      while (osMessageQueueGet(rxQueueHandle, &c, NULL, 0) == osOK) parse_byte(c);  // drain the rest
    }

    if (g_print) {   // keyboard feedback
      g_print = 0;
      char msg[64];
      snprintf(msg, sizeof msg, "servo %u (%s): %u%%\r\n",
               (unsigned)(g_sel + 1), NAMES[g_sel], (unsigned)g_target_pct[g_sel]);
      say(msg);
    }

    uint32_t now = HAL_GetTick();
    if (link_up && (now - last_pkt_ms > LINK_TIMEOUT_MS)) {
      link_up = 0;
      say("link lost (holding position)\r\n");
    }

    if (now - last_blink_ms >= (link_up ? 100u : 500u)) {
      last_blink_ms = now;
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartControlTask */
/**
* @brief Function implementing the controlTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  // CONTROL TASK (highest priority): every 20 ms exactly, step each finger toward its
  // target (smoothing) and run grip detection. osDelayUntil keeps a fixed rhythm even
  // if one pass takes a bit longer.
  uint32_t next = osKernelGetTickCount();
  for(;;)
  {
    next += CONTROL_MS;
    osDelayUntil(next);
    uint32_t now = HAL_GetTick();

    if (grip_toggle_req) {
      grip_toggle_req = 0;
      grip_enabled = !grip_enabled;
      grip_clear_all();
      say(grip_enabled ? "grip detection ON\r\n" : "grip detection OFF\r\n");
    }

    for (uint8_t i = 0; i < NUM_FINGERS; i++) {
      int32_t target = pct_to_us(i, eff_pct(i));      // grip hold point applied
      int32_t diff   = target - (int32_t)g_current_us[i];
      if (diff >  MAX_STEP_US) diff =  MAX_STEP_US;
      if (diff < -MAX_STEP_US) diff = -MAX_STEP_US;
      if (diff > SETTLE_US || diff < -SETTLE_US) last_move_ms = now;  // real movement
      g_current_us[i] = (uint16_t)(g_current_us[i] + diff);
      servo_write(i, g_current_us[i]);
    }
    grip_update(now);
  }
  /* USER CODE END StartControlTask */
}

/* USER CODE BEGIN Header_StartSensorTask */
/**
* @brief Function implementing the sensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void *argument)
{
  /* USER CODE BEGIN StartSensorTask */
  // SENSOR TASK: read the INA219 over I2C every 50 ms. If it isn't found, retry each second.
  ina_init();
  uint32_t next = osKernelGetTickCount();
  for(;;)
  {
    if (!ina_ok) {
      osDelay(1000);
      ina_init();
      next = osKernelGetTickCount();
      continue;
    }
    next += INA_READ_MS;
    osDelayUntil(next);
    if (!ina_update()) ina_errors++;

    if (verbose) {
      uint32_t now = HAL_GetTick();
      char vmsg[48];
      int still = (now - last_move_ms) >= SETTLE_MS;
      snprintf(vmsg, sizeof vmsg, "%lu ms  %d mA  %s\r\n",
               (unsigned long)(now % 100000), (int)g_current_mA, still ? "still" : "moving");
      say(vmsg);
    }
  }
  /* USER CODE END StartSensorTask */
}

/* USER CODE BEGIN Header_StartStatsTask */
/**
* @brief Function implementing the statsTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartStatsTask */
void StartStatsTask(void *argument)
{
  /* USER CODE BEGIN StartStatsTask */
  // STATS TASK (lowest priority): once a second, print link, current and grip status.
  // Because it's lowest priority, a long printout can never delay the servos.
  uint32_t good_at_last = 0, bad_at_last = 0;
  uint8_t  ina_reported = 0;
  uint32_t next = osKernelGetTickCount();
  for(;;)
  {
    next += STATS_MS;
    osDelayUntil(next);

    uint32_t good = pkt_good - good_at_last;
    uint32_t bad  = pkt_bad  - bad_at_last;
    good_at_last = pkt_good;
    bad_at_last  = pkt_bad;
    if (good || bad) {
      char msg[80];
      snprintf(msg, sizeof msg, "pkts/s: %lu  bad: %lu  overflow: %lu\r\n",
               (unsigned long)good, (unsigned long)bad, (unsigned long)rx_overflows);
      say(msg);
    }

    if (!ina_ok) {
      if (!ina_reported) { say("INA219 not found - check SDA/SCL/3V/GND\r\n"); ina_reported = 1; }
      continue;
    }

    char msg[96];
    int ma   = (int)g_current_mA;
    int peak = (int)g_peak_mA;
    int mv   = (int)(g_bus_V * 1000.0f);
    g_peak_mA = 0;
    snprintf(msg, sizeof msg, "servo current: %d mA  (peak %d mA)  bus: %d.%02d V  i2c errors: %lu\r\n",
             ma, peak, mv / 1000, (mv % 1000) / 10, (unsigned long)ina_errors);
    say(msg);

    char gmsg[96];
    int n = snprintf(gmsg, sizeof gmsg, "grip: %s  idle %d mA  holding:",
                     grip_enabled ? "on" : "off", (int)idle_mA);
    uint8_t any = 0;
    for (uint8_t i = 0; i < NUM_FINGERS && n < (int)sizeof gmsg - 12; i++)
      if (g_limit[i] != NO_LIMIT && grip_state == GRIP_WATCH) {
        n += snprintf(gmsg + n, sizeof gmsg - n, " %s", NAMES[i]);
        any = 1;
      }
    if (!any) n += snprintf(gmsg + n, sizeof gmsg - n, " none");
    snprintf(gmsg + n, sizeof gmsg - n, "\r\n");
    say(gmsg);
  }
  /* USER CODE END StartStatsTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
