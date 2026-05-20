/**
 * @file wifi_config.h
 * @brief WiFi / UDP parameters shared by both sides.
 *
 *  Aircraft runs as a WiFi Access Point.
 *  Ground connects as a Station.
 *
 *  No router required — works in the field out of the box.
 *
 *  All values here can be overridden via build_flags in platformio.ini,
 *  e.g.  -DWIFI_SSID='"MyPlane"'  (note the inner quotes).
 */
#ifndef WIFI_CONFIG_H
#define WIFI_CONFIG_H

/* ── Network identity ──────────────────────────────── */
#ifndef WIFI_SSID
#  define WIFI_SSID        "RC_PLANE_V2"
#endif

#ifndef WIFI_PASSWORD
#  define WIFI_PASSWORD    "rcplane2024"   /* min 8 chars for WPA2 */
#endif

/* ── Fixed IPs (AP assigns these, no DHCP race) ────── */
#ifndef WIFI_AP_IP
#  define WIFI_AP_IP       "192.168.4.1"  /* Aircraft AP address   */
#endif

#ifndef WIFI_GND_IP
#  define WIFI_GND_IP      "192.168.4.2"  /* Ground station address */
#endif

#ifndef WIFI_SUBNET
#  define WIFI_SUBNET      "255.255.255.0"
#endif

/* ── UDP ports ─────────────────────────────────────── */
#ifndef WIFI_CMD_PORT
#  define WIFI_CMD_PORT    5005           /* Ground → Aircraft */
#endif

#ifndef WIFI_TEL_PORT
#  define WIFI_TEL_PORT    5006           /* Aircraft → Ground */
#endif

/* ── Timeouts ──────────────────────────────────────── */
#ifndef WIFI_CONNECT_TIMEOUT_MS
#  define WIFI_CONNECT_TIMEOUT_MS  8000   /* STA initial connect timeout */
#endif

#ifndef WIFI_RECONNECT_INTERVAL_MS
#  define WIFI_RECONNECT_INTERVAL_MS  3000  /* retry interval after link loss */
#endif

#endif /* WIFI_CONFIG_H */
