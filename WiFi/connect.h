// Includes
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"
#include <stdio.h>

// Wifi information
#define WIFI_SSID "Sean Tao\xE2\x80\x99s iPhone"
#define WIFI_PASSWORD "password"
#define TIMEOUT_30S_MS 30000

uint32_t auth = CYW43_AUTH_WPA2_AES_PSK;

// Function for connecting to a WiFi access point
int connectWifi(const char *ssid, const char *pass, uint32_t auth) {

  // Initialize the hardware
  if (cyw43_arch_init()) {
    printf("Failed to initialize hardware.\n");
    return 1;
  }

  // Make sure the LED is off
  cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);

  // Put the device into station mode
  cyw43_arch_enable_sta_mode(); // keep the radio awake

  cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM); // keep the radio awake

  // Print a status message
  printf("Attempting connection . . . \n");

  // Connect to the network
  // give up after 30 s instead of possibly waiting forever
  int err =
      cyw43_arch_wifi_connect_timeout_ms(ssid, pass, auth, TIMEOUT_30S_MS);
  if (err) {
    int status = cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA);
    printf("connect error %d, link status %d\n", err, status);
    // link status: -1 = failed, -2 = network not found, -3 = wrong password
    return 2;
  }

  // Use the LED to indicate connection success
  cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);

  // Report the IP, netmask, and gateway that we've been assigned
  printf("IP: %s\n", ip4addr_ntoa(netif_ip_addr4(netif_default)));
  printf("Mask: %s\n", ip4addr_ntoa(netif_ip_netmask4(netif_default)));
  printf("Gateway: %s\n", ip4addr_ntoa(netif_ip_gw4(netif_default)));

  return 0;
}