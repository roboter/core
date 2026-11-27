#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <unistd.h>
#include <sys/select.h>
#include "shm_stream.h"

int main(void) {
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("open /dev/mem (run with sudo)");
        return 1;
    }

    size_t map_size = 8192;
    void *base = mmap(NULL, map_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, GRBL_SHM_PHYS_ADDR);
    if (base == MAP_FAILED) {
        perror("mmap");
        close(fd);
        return 1;
    }

    volatile grbl_shm_t *shm = (volatile grbl_shm_t *)base;
    if (shm->magic != GRBL_SHM_MAGIC) {
        fprintf(stderr, "Waiting for grblHAL M4 (magic=0x%08x)...\n", shm->magic);
        while (shm->magic != GRBL_SHM_MAGIC) {
            usleep(10000);
        }
    }
    fprintf(stderr, "Connected to grblHAL M4 shared-memory stream @ 0x%08x\n", GRBL_SHM_PHYS_ADDR);

    while (1) {
        /* M4 -> A9 (TX) */
        while (shm->m4_to_a9_rd != shm->m4_to_a9_wr) {
            uint8_t c = shm->tx_buf[shm->m4_to_a9_rd & (GRBL_SHM_TX_SIZE - 1u)];
            shm->m4_to_a9_rd++;
            putchar(c);
            fflush(stdout);
        }

        /* A9 -> M4 (RX from stdin) */
        fd_set rfds;
        struct timeval tv = { .tv_sec = 0, .tv_usec = 2000 };
        FD_ZERO(&rfds);
        FD_SET(STDIN_FILENO, &rfds);
        if (select(STDIN_FILENO + 1, &rfds, NULL, NULL, &tv) > 0) {
            uint8_t buf[128];
            ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
            if (n <= 0) break;
            for (ssize_t i = 0; i < n; i++) {
                while (((shm->a9_to_m4_wr - shm->a9_to_m4_rd) & (GRBL_SHM_RX_SIZE - 1u)) >= (GRBL_SHM_RX_SIZE - 1u)) {
                    usleep(500);
                }
                shm->rx_buf[shm->a9_to_m4_wr & (GRBL_SHM_RX_SIZE - 1u)] = buf[i];
                __sync_synchronize();
                shm->a9_to_m4_wr++;
            }
        }
    }

    munmap(base, map_size);
    close(fd);
    return 0;
}
