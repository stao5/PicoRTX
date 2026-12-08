// just for testing

#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"

#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "lwip/netif.h"

#define WIFI_SSID "iPhone"
#define WIFI_PASSWORD ""

#define UDP_PORT 4444

static struct udp_pcb *pcb;

// Receive responses from slaves
static void udp_recv_callback(
    void *arg,
    struct udp_pcb *upcb,
    struct pbuf *p,
    const ip_addr_t *addr,
    u16_t port)
{
    if (p == NULL)
        return;

    char buffer[64];

    uint16_t len = p->tot_len;

    if (len >= sizeof(buffer))
        len = sizeof(buffer) - 1;

    pbuf_copy_partial(p, buffer, len, 0);
    buffer[len] = '\0';

    printf("Received: %s from %s\n",
           buffer, ipaddr_ntoa(addr));

    pbuf_free(p);
}

int main()
{
    stdio_init_all();

    // Initialize Wi-Fi
    if (cyw43_arch_init()) {
        printf("Wi-Fi initialization failed\n");
        return 1;
    }

    cyw43_arch_enable_sta_mode();

    printf("Connecting to Wi-Fi...\n");

    if (cyw43_arch_wifi_connect_timeout_ms(
            WIFI_SSID,
            WIFI_PASSWORD,
            CYW43_AUTH_WPA2_AES_PSK,
            30000)) {

        printf("Connection failed\n");
        return 1;
    }

    printf("Master IP: %s\n",
           ip4addr_ntoa(netif_ip4_addr(netif_list)));

    // Initialize UDP
    cyw43_arch_lwip_begin();

    pcb = udp_new();

    if (pcb == NULL) {
        cyw43_arch_lwip_end();
        return 1;
    }

    ip_set_option(pcb, SOF_BROADCAST);

    if (udp_bind(pcb, IP_ADDR_ANY, UDP_PORT) != ERR_OK) {
        udp_remove(pcb);
        cyw43_arch_lwip_end();
        printf("UDP bind failed\n");
        return 1;
    }

    udp_recv(pcb, udp_recv_callback, NULL);

    cyw43_arch_lwip_end();

    // Broadcast destination
    ip_addr_t broadcast_addr;
    ipaddr_aton("255.255.255.255", &broadcast_addr);

    while (1) {

        cyw43_arch_lwip_begin();

        struct pbuf *p = pbuf_alloc(
            PBUF_TRANSPORT,
            5,
            PBUF_RAM);

        if (p != NULL) {

            memcpy(p->payload, "ready", 5);

            err_t err = udp_sendto(
                pcb,
                p,
                &broadcast_addr,
                UDP_PORT);

            pbuf_free(p);

            if (err == ERR_OK)
                printf("Broadcasted ready\n");
            else
                printf("UDP send error: %d\n", err);
        }

        cyw43_arch_lwip_end();

        sleep_ms(100);
    }
}
