/*
 * fatfs_sd.c - VERSION "MAGIE DE L'AMI"
 */

#include "fatfs_sd.h"
#include "main.h"

/* On récupère le bus SPI1 défini dans main.c */
extern SPI_HandleTypeDef hspi1;

/* Macros CS */
#define SD_CS_PORT SD_CS_GPIO_Port
#define SD_CS_PIN  SD_CS_Pin
#define SD_CS_LOW()   HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_RESET)
#define SD_CS_HIGH()  HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_SET)

static volatile DSTATUS Stat = STA_NOINIT;
static uint8_t CardType;

/* ========================================================= */
/* --- ASTUCE DE L'AMI : CHANGER LA VITESSE EN PLEIN VOL --- */
/* ========================================================= */
static void SPI_SetSpeed(uint8_t fast) {
    __HAL_SPI_DISABLE(&hspi1);
    /* Lent au début (256), Rapide ensuite (8) */
    hspi1.Init.BaudRatePrescaler = fast ? SPI_BAUDRATEPRESCALER_8 : SPI_BAUDRATEPRESCALER_256;
    HAL_SPI_Init(&hspi1);
    __HAL_SPI_ENABLE(&hspi1);
}

/* Fonction bas niveau de l'ami : Transfert d'un octet */
static uint8_t SPI_TransferByte(uint8_t data) {
    uint8_t rxData = 0xFF;
    HAL_SPI_TransmitReceive(&hspi1, &data, &rxData, 1, 10);
    return rxData;
}

/* Fonction de commande de l'ami */
static uint8_t SD_SendCmd(uint8_t cmd, uint32_t arg) {
    uint8_t response;

    /* Attente de la carte */
    for (int i = 0; i < 0xFFFF; i++) {
        if (SPI_TransferByte(0xFF) == 0xFF) break;
    }

    SPI_TransferByte(cmd | 0x40);
    SPI_TransferByte((uint8_t)(arg >> 24));
    SPI_TransferByte((uint8_t)(arg >> 16));
    SPI_TransferByte((uint8_t)(arg >> 8));
    SPI_TransferByte((uint8_t)arg);

    uint8_t crc = 0x01;
    if (cmd == 0) crc = 0x95;
    if (cmd == 8) crc = 0x87;
    SPI_TransferByte(crc);

    for (int i = 0; i < 10; i++) {
        response = SPI_TransferByte(0xFF);
        if ((response & 0x80) == 0) break;
    }
    return response;
}


DSTATUS SD_disk_initialize(BYTE pdrv) {
    uint8_t res[4], attempts;
    if (pdrv) return STA_NOINIT;

    /* 1. MUST start slow (100-400kHz) */
    SPI_SetSpeed(0);
    HAL_Delay(10);

    /* 2. Send 80+ dummy clock cycles with CS HIGH */
    SD_CS_HIGH();
    for (int i = 0; i < 10; i++) SPI_TransferByte(0xFF);

    /* 3. Software Reset (CMD0) */
    SD_CS_LOW();
    attempts = 0;
    while (SD_SendCmd(0, 0) != 0x01) {
        attempts++;
        if (attempts > 10) { SD_CS_HIGH(); return STA_NOINIT; }
    }

    /* 4. Check voltage (CMD8) */
    if (SD_SendCmd(8, 0x1AA) == 0x01) {
        for (int i = 0; i < 4; i++) res[i] = SPI_TransferByte(0xFF);
        if (res[2] != 0x01 || res[3] != 0xAA) { SD_CS_HIGH(); return STA_NOINIT; }
    }

    /* 5. Initialize Card (ACMD41) */
    attempts = 0;
    uint8_t ready = 0;
    do {
        SD_SendCmd(55, 0); // CMD55
        ready = SD_SendCmd(41, 0x40000000); // ACMD41
        attempts++;
        if (attempts > 100) { SD_CS_HIGH(); return STA_NOINIT; }
        HAL_Delay(10); // LA FAMEUSE PAUSE DE RESPIRATION
    } while (ready != 0x00);

    /* 6. Set block length to 512 bytes */
    SD_SendCmd(16, 512);
    SD_CS_HIGH();

    /* 7. Initialization done. Crank SPI clock up! */
    SPI_SetSpeed(1);

    Stat = 0;
    CardType = 2; // SDHC
    return Stat;
}

/* --- LE RESTE DES FONCTIONS --- */
DSTATUS SD_disk_status(BYTE pdrv) {
    if (pdrv) return STA_NOINIT;
    return Stat;
}

DRESULT SD_disk_read(BYTE pdrv, BYTE* buff, DWORD sector, UINT count) {
    if (pdrv || !count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    if (count == 1) {
        SD_CS_LOW();
        if (SD_SendCmd(17, sector) == 0) {
            uint16_t timeout = 0xFFFF;
            while (SPI_TransferByte(0xFF) != 0xFE && timeout) timeout--;
            if (timeout) {
                for (int i = 0; i < 512; i++) buff[i] = SPI_TransferByte(0xFF);
                SPI_TransferByte(0xFF); SPI_TransferByte(0xFF); // CRC
            }
        }
        SD_CS_HIGH();
    }
    return RES_OK;
}

DRESULT SD_disk_write(BYTE pdrv, const BYTE* buff, DWORD sector, UINT count) {
    if (pdrv || !count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    if (count == 1) {
        SD_CS_LOW();
        if (SD_SendCmd(24, sector) == 0) {
            SPI_TransferByte(0xFF);
            SPI_TransferByte(0xFE);
            for (int i = 0; i < 512; i++) SPI_TransferByte(buff[i]);
            SPI_TransferByte(0xFF); SPI_TransferByte(0xFF);
            if ((SPI_TransferByte(0xFF) & 0x1F) == 0x05) {
                while (SPI_TransferByte(0xFF) == 0); // Wait busy
            }
        }
        SD_CS_HIGH();
    }
    return RES_OK;
}

DRESULT SD_disk_ioctl(BYTE pdrv, BYTE cmd, void* buff) {
    DRESULT res = RES_ERROR;
    if (pdrv) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    SD_CS_LOW();
    switch (cmd) {
        case CTRL_SYNC:
            while (SPI_TransferByte(0xFF) == 0);
            res = RES_OK; break;
        case GET_SECTOR_SIZE:
            *(WORD*)buff = 512;
            res = RES_OK; break;
        case GET_BLOCK_SIZE:
            *(DWORD*)buff = 1;
            res = RES_OK; break;
    }
    SD_CS_HIGH();
    return res;
}
