#ifndef CONNECTION_CONFIG_H
#define CONNECTION_CONFIG_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ==============================================================================
 *  [IMPORTANT / 烧录前必改] 无线配对与加密统一配置文件
 * ==============================================================================
 *  firmware_tx 与 firmware_rx 共用本文件，修改此处后直接重新编译双端即可生效。
 *  复刻或更换开发板时，请务必替换为自己两块 ESP32-S3 的真实 MAC 与自定义密钥。
 * ==============================================================================
 */


// 接收机 (RX) Wi-Fi STA MAC 地址
#ifndef RX_MAC_ADDRESS
#define RX_MAC_ADDRESS    "XX:XX:XX:XX:XX:XX"
#endif

// 发射机 (TX) Wi-Fi STA MAC 地址
#ifndef TX_MAC_ADDRESS
#define TX_MAC_ADDRESS    "XX:XX:XX:XX:XX:XX"
#endif

// 固定 Wi-Fi / ESP-NOW 信道 (1..14，双端必须一致)
#ifndef ESPNOW_CHANNEL
#define ESPNOW_CHANNEL    6
#endif

// 是否启用 ESP-NOW 硬件 AES-128-CCMP 加密 (true 开启，false 关闭)
#ifndef ENABLE_ENCRYPTION
#define ENABLE_ENCRYPTION true
#endif

// AES-128-CCMP 密钥 (必须严格为 16 字节 ASCII 字符串；复刻时建议自行修改)
#ifndef ENCRYPTION_KEY
#define ENCRYPTION_KEY    "0123456789abcdef"
#endif



#ifdef __cplusplus
}
#endif

#endif // CONNECTION_CONFIG_H
