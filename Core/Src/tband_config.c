/**
 * @file tband_config.h
 * @brief Tonbandgeraet configuration & integration with project.
 * @author Philipp Schilk, 2024
 */

#include "tband.h"

#include "main.h"
#include "string.h"

// ==== Timestamp ==============================================================

/**
 * @brief Tonbandgeraet timestamp callback.
 *
 * @return current timestamp, in nanoseconds.
 */
uint64_t traceport_timestamp(void) {
  uint32_t msb_a = htim5.Instance->CNT;
  uint32_t lsb_a = htim2.Instance->CNT;
  uint32_t msb_b = htim5.Instance->CNT;

  if (msb_a == msb_b) {
    uint64_t result = lsb_a | (((uint64_t)msb_a) << 32);
    return result;
  } else {
    uint32_t lsb_b = htim2.Instance->CNT;
    uint64_t result = lsb_b | (((uint64_t)msb_b) << 32);
    return result;
  }
}

// ==== Buffer Handling ========================================================

/**
 * @brief Global flag indicating that snapshot acquisition has finished.
 */
volatile bool TRACING_SNAPSHOT_BUF_FULL = false;

/**
 * @brief Tonbandgeraet snapshot buffer full callback.
 */
void traceport_snapshot_done(void) { TRACING_SNAPSHOT_BUF_FULL = true; }

static inline void dump_buffer(const uint8_t *inp, size_t len, size_t *global_idx) {

  static const char hex_lut[] = {'0', '1', '2', '3', '4', '5', '6', '7', '8', '9', 'A', 'B', 'C', 'D', 'E', 'F'};
  char buf[4] = "xx\n";

  for (size_t i = 0; i < len; i++) {
    buf[0] = hex_lut[(inp[i] >> 4) & 0xF];
    buf[1] = hex_lut[(inp[i] >> 0) & 0xF];
    if ((*global_idx)++ % 48 == 47) {
      HAL_UART_Transmit(&huart2, (uint8_t *)buf, 3, 10);
    } else {
      HAL_UART_Transmit(&huart2, (uint8_t *)buf, 2, 10);
    }
  }
}

void stop_and_dump_trace(void) {

  // Generate finally dummy trace event to prevent final events not being properly
  // rendered if no more events are being generated.
  tband_evtmarker(0, "");

  // Disable interrupts so no other code can run anymore:
  __disable_irq();

  // Stop tracer if it is still running:
  if (!TRACING_SNAPSHOT_BUF_FULL) {
    tband_stop_snapshot();
  }

  // Wait for tracing to finish:
  while (!tband_tracing_finished()) {
  }

  // Reset UART if anything was in progress:
  HAL_UART_Abort(&huart2);

  // Print trace buffers via UART:
  char *msg = "\n\n==== START OF TONBANDGERAET BUFFER ====\n\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);

  size_t print_idx = 0;

  const uint8_t *buf = (uint8_t *)tband_get_metadata_buf(0);
  size_t len = tband_get_metadata_buf_amnt(0);
  dump_buffer(buf, len, &print_idx);

  buf = (uint8_t *)tband_get_core_snapshot_buf(0);
  len = tband_get_core_snapshot_buf_amnt(0);
  dump_buffer(buf, len, &print_idx);

  msg = "\n\n==== END OF TONBANDGERAET BUFFER ====\n\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);
  msg = "\n\nViewer: https://lectures.pbl.ee.ethz.ch/es/Tonbandgeraet/\n\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);

  while (1) {
    __NOP();
  }
}

void tband_stop_and_dump_IRQHandler(uint16_t GPIO_Pin) {
  /* EXTI line interrupt detected */
  if (__HAL_GPIO_EXTI_GET_IT(GPIO_Pin) != 0x00u) {
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_Pin);
    stop_and_dump_trace();
  }
}
