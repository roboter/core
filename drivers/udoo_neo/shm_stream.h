#ifndef _GRBL_SHM_STREAM_H_
#define _GRBL_SHM_STREAM_H_

#include <stdint.h>

/* Reserved uncached M4 DDR region (inside 16 MB 0x8400_0000 no-map carveout) */
#define GRBL_SHM_PHYS_ADDR 0x84700000u
#define GRBL_SHM_MAGIC     0x4752424Cu /* "GRBL" */
#define GRBL_SHM_RX_SIZE   2048u      /* Must be power of 2 */
#define GRBL_SHM_TX_SIZE   4096u      /* Must be power of 2 */

typedef struct {
    volatile uint32_t magic;
    volatile uint32_t a9_to_m4_wr;
    volatile uint32_t a9_to_m4_rd;
    volatile uint32_t m4_to_a9_wr;
    volatile uint32_t m4_to_a9_rd;
    uint8_t rx_buf[GRBL_SHM_RX_SIZE];
    uint8_t tx_buf[GRBL_SHM_TX_SIZE];
} grbl_shm_t;

#endif /* _GRBL_SHM_STREAM_H_ */
