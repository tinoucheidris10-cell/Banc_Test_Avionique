/**
 * Fichier de configuration corrigé pour l'Avionique - STM32L4
 */

#ifndef __SSD1306_CONF_H__
#define __SSD1306_CONF_H__

/* 1. SELECTION DE LA CARTE : Ta carte est une L4 */
// #include "stm32f0xx_hal.h"
// #include "stm32f1xx_hal.h"
// #include "stm32f4xx_hal.h"
#include "stm32l4xx_hal.h"   /* <--- LA BONNE LIGNE POUR TOI EST ICI */
// #include "stm32f3xx_hal.h"

/* 2. SELECTION DU PROTOCOLE : On utilise l'I2C */
#define SSD1306_USE_I2C      /* <--- PROTOCOLE ACTIVÉ */
// #define SSD1306_USE_SPI

/* 3. CONFIGURATION I2C (Branchement par défaut de la librairie) */
#ifndef SSD1306_I2C_PORT
#define SSD1306_I2C_PORT        hi2c1
#endif

#ifndef SSD1306_I2C_ADDR
#define SSD1306_I2C_ADDR        (0x3C << 1)
#endif

/* 4. DIMENSIONS DE TON ECRAN OLED (128x64 pixels) */
#ifndef SSD1306_HEIGHT
#define SSD1306_HEIGHT          64
#endif

#ifndef SSD1306_WIDTH
#define SSD1306_WIDTH           128
#endif
/* 5. ACTIVATION DES POLICES D'ÉCRITURE (L'oubli était là !) */
#define SSD1306_INCLUDE_FONT_7x10
#define SSD1306_INCLUDE_FONT_11x18

#endif /* __SSD1306_CONF_H__ */
