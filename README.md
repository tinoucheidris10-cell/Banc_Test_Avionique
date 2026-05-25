# Banc de Test Avionique — STM32L432KC

Projet embarqué simulant un calculateur de bord avionique.

## Matériel
- STM32L432KC(ARM Cortex-M4, 80 MHz)
- IMU ICM-20948 (I2C)
- Baromètre BMP280 (I2C)
- Capteur température LM35 (ADC)
- Écran OLED SSD1306 (I2C)
- Carte micro-SD (SPI + FATFS)
- Servo-moteur (PWM)
- Émetteur ARINC 429 (GPIO)

## Librairies utilisées
- ssd1306 — pilote OLED (Alexander Lutsai, MIT)
- FatFS R0.15 — système de fichiers FAT (ChaN)
- fatfs_sd — couche SPI pour SD (kiwih, MIT)
- STM32 HAL — STMicroelectronics

## Versions
| Version | Fonctionnalité |
|---|---|
| v1.0 | IMU ICM-20948 |
| v2.0 | BMP280 |
| v3.0 | Micro-SD FATFS |
| v4.0 | ARINC 429 |
| v5.0 | ADC LM35 |
