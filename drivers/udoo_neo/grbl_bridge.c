#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include "shm_stream.h"

static void run_bridge(volatile grbl_shm_t *shm, int in_fd, int out_fd) {
    while (1) {
        /* M4 -> A9 (TX) */
        while (shm->m4_to_a9_rd != shm->m4_to_a9_wr) {
            uint8_t c = shm->tx_buf[shm->m4_to_a9_rd & (GRBL_SHM_TX_SIZE - 1u)];
            shm->m4_to_a9_rd++;
            if (write(out_fd, &c, 1) <= 0)
                return;
        }

        /* A9 -> M4 (RX) */
        fd_set rfds;
        struct timeval tv = { .tv_sec = 0, .tv_usec = 2000 };
        FD_ZERO(&rfds);
        FD_SET(in_fd, &rfds);
        if (select(in_fd + 1, &rfds, NULL, NULL, &tv) > 0) {
            uint8_t buf[128];
            ssize_t n = read(in_fd, buf, sizeof(buf));
            if (n <= 0)
                return;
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
}

int main(int argc, char **argv) {
    int listen_port = 0;
    if (argc == 3 && strcmp(argv[1], "--listen") == 0) {
        listen_port = atoi(argv[2]);
    }

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("open /dev/mem");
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

    if (listen_port > 0) {
        int srv = socket(AF_INET, SOCK_STREAM, 0);
        int opt = 1;
        setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
        struct sockaddr_in addr = {
            .sin_family = AF_INET,
            .sin_addr.s_addr = INADDR_ANY,
            .sin_port = htons((uint16_t)listen_port)
        };
        if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(srv, 1) < 0) {
            perror("bind/listen");
            return 1;
        }
        fprintf(stderr, "Listening for CNCjs on TCP port %d...\n", listen_port);
        while (1) {
            int cli = accept(srv, NULL, NULL);
            if (cli >= 0) {
                run_bridge(shm, cli, cli);
                close(cli);
            }
        }
    } else {
        run_bridge(shm, STDIN_FILENO, STDOUT_FILENO);
    }

    munmap(base, map_size);
    close(fd);
    return 0;
}
