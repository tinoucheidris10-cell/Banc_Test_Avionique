/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Code principal - Banc de Test Avionique
 * @author         : Commandant de bord (Toi !)
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>    /* Pour les calculs atan2, cos, sin, sqrt */
#include "ssd1306.h" /* Librairie de l'écran OLED */
#include "ssd1306_fonts.h"
#include <string.h>
#include "fatfs_sd.h"

/* --- LES DICTIONNAIRES MANQUANTS --- */
#include "fatfs.h" /* Contient USERPath et MX_FATFS_Init */
#include "ff.h"    /* Contient FATFS, FIL, FRESULT, FR_OK... */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LED_ROULIS_Pin GPIO_PIN_1
#define LED_ROULIS_GPIO_Port GPIOA
#define LED_TANGAGE_Pin GPIO_PIN_4
#define LED_TANGAGE_GPIO_Port GPIOA
#define SD_CS_Pin GPIO_PIN_11
#define SD_CS_GPIO_Port GPIOA

#define ARINC_TX_A_PORT GPIOB
#define ARINC_TX_A_PIN GPIO_PIN_0
#define ARINC_TX_B_PORT GPIOB
#define ARINC_TX_B_PIN GPIO_PIN_1

#define TX_A_HIGH() HAL_GPIO_WritePin(ARINC_TX_A_PORT, ARINC_TX_A_PIN, GPIO_PIN_SET)
#define TX_A_LOW() HAL_GPIO_WritePin(ARINC_TX_A_PORT, ARINC_TX_A_PIN, GPIO_PIN_RESET)
#define TX_B_HIGH() HAL_GPIO_WritePin(ARINC_TX_B_PORT, ARINC_TX_B_PIN, GPIO_PIN_SET)
#define TX_B_LOW() HAL_GPIO_WritePin(ARINC_TX_B_PORT, ARINC_TX_B_PIN, GPIO_PIN_RESET)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
/* -- VARIABLES DE VOL  -- */
float avion_pression = 1013.25f; /* hPa (Atmosphère Standard) */
float avion_temperature = 22.5f; /* °Celsius */
float avion_roulis = 0.0f;       /* Degrés (Roll) */
float avion_tangage = 0.0f;      /* Degrés (Pitch) */
float avion_lacet = 0.0f;        /* Degrés (Yaw) */

FIL fichier_vol;    /* Le fichier CSV */
FRESULT fresult;    /* Le code d'erreur/succès */
UINT bytes_written; /* Compteur d'octets écrits */

float temps_vol = 0.0f; /* Chronomètre pour le graphique */
/* Variable modifiée par l'interruption matérielle  */
volatile uint8_t flag_5Hz = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */
/* Prototypes des fonctions matérielles */
void BMP280_Init(void);
void BMP280_Read(float *temp, float *pres);
void MX_FATFS_Init(void);
void delay_us(uint16_t us);
uint32_t ARINC_Build_Word(float pression);
void ARINC_Transmit(uint32_t word);
void ADC_BareMetal_Init(void);
uint16_t ADC_BareMetal_Read(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* (La fonction ARINC viendra se placer ici plus tard) */
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

    /* USER CODE BEGIN 1 */

    /* USER CODE END 1 */

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    SystemClock_Config();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_TIM6_Init();
    MX_TIM1_Init();
    MX_USART2_UART_Init();
    MX_SPI1_Init();
    MX_FATFS_Init();
    /* USER CODE BEGIN 2 */

    USERPath[0] = '0';
    USERPath[1] = ':';
    USERPath[2] = '\0';
    USERPath[3] = '\0';
    printf("\r\n***************************************\r\n");
    printf("   BANC DE TEST AVIONIQUE - DEMARRAGE\r\n");
    printf("***************************************\r\n");
    printf("\r\n--- DEMARRAGE SCANNER I2C ---\r\n");


    /* 1. Lancement du Métronome (Timer 6) en mode Interruption */
    htim6.Instance->ARR = 1999;
    HAL_TIM_Base_Start_IT(&htim6);


    /* 2. Réveil de la Centrale Inertielle (IMU ICM-20948) */
    uint8_t reveil = 0x01;
    if (HAL_I2C_Mem_Write(&hi2c1, 0xD2, 0x06, 1, &reveil, 1, 100) != HAL_OK)
    {
        printf("ERREUR : Impossible de reveiller l'IMU !\r\n");
    }
    else
    {
        printf("IMU OK !\r\n");
    }

    /* 3. Initialisation du Baromètre (BMP280) */
    BMP280_Init();
    printf("Barometre OK !\r\n");

    /* 4. Démarrage du signal PWM pour le Servomoteur (Timer 1) */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    TIM1->CCR1 = 1500; /* Position neutre (90°) = 1500 microsecondes */

    /* 5. Initialisation de l'écran OLED */
    ssd1306_Init();
    ssd1306_Fill(Black);
    ssd1306_SetCursor(15, 20);
    ssd1306_WriteString("AVIONIQUE", Font_11x18, White);
    ssd1306_UpdateScreen();
    HAL_Delay(1500); /* Pause de 1.5s pour afficher le logo */

    HAL_Delay(1000);

    fresult = f_mount(&USERFatFS, "0:", 1);

    if (fresult == FR_OK)
    {
        printf("Carte SD montee!\r\n");
        fresult = f_open(&fichier_vol, "0:VOL_DATA.CSV", FA_CREATE_ALWAYS | FA_WRITE);
        printf("f_open: %d\r\n", fresult);
        if (fresult == FR_OK)
        {
            printf("Fichier cree!\r\n");
            char header[] = "Temps(s),Pression(hPa),Temp(C),Roulis(deg),Tangage(deg),Lacet(deg)\n";
            f_write(&fichier_vol, header, strlen(header), &bytes_written);
            f_close(&fichier_vol);
        }
    }

    ADC_BareMetal_Init();
    printf("ADC initialise pour le LM35 !\r\n");
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* Le processeur attend ici que le Timer 6 lève le drapeau (5 fois par seconde) */
        if (flag_5Hz == 1)
        {
            flag_5Hz = 0; /* On baisse le drapeau immédiatement pour le prochain cycle */

            /* --- ETAPE 1 : ACQUISITION CAPTEURS --- */

            /* Lecture de l'IMU : 12 octets (6 pour Accéléromètre, 6 pour Gyroscope) */
            uint8_t buffer[12];
            if (HAL_I2C_Mem_Read(&hi2c1, 0xD2, 0x2D, 1, buffer, 12, 10) == HAL_OK)
            {

                /* Recomposition des valeurs 16 bits */
                int16_t accel_x = (buffer[0] << 8) | buffer[1];
                int16_t accel_y = (buffer[2] << 8) | buffer[3];
                int16_t accel_z = (buffer[4] << 8) | buffer[5];
                int16_t gyro_z = (buffer[10] << 8) | buffer[11];

                /* Calcul Roulis et Tangage (Basé sur la gravité terrestre) */
                avion_roulis = atan2(accel_y, accel_z) * 180.0 / 3.14159265;
                avion_roulis = avion_roulis + 2.2f; // correction offset
                avion_tangage = atan2(-accel_x, sqrt(accel_y * accel_y + accel_z * accel_z)) * 180.0 / 3.14159265;
                avion_tangage = avion_tangage + 1.0f; // correction offset

                /* Calcul Lacet (Basé sur la vitesse de rotation) */
                float vitesse_rotation_z = (float)gyro_z / 131.0f; /* 131 LSB/°/s est la doc constructeur */
                if (vitesse_rotation_z > 1.0f || vitesse_rotation_z < -1.0f)
                {                                               // Seuil pour éviter la dérive
                    avion_lacet += (vitesse_rotation_z * 0.2f); // Intégration : Vitesse * Temps (1/5Hz = 0.2s)
                }
            }

            /* Lecture de la Pression et Température */
            BMP280_Read(&avion_temperature, &avion_pression);
            uint32_t mot_arinc = ARINC_Build_Word(avion_pression);
            ARINC_Transmit(mot_arinc);

            /* --- FP2 : ENREGISTREMENT SUR MICRO SD --- */

            temps_vol += 0.2f;
            char buffer_sd[128];
            sprintf(buffer_sd, "%.1f,%.0f,%.1f,%.1f,%.1f,%.1f\n",
                    temps_vol, avion_pression, avion_temperature,
                    avion_roulis, avion_tangage, avion_lacet);

            /* 2. On ouvre, on écrit, et on referme immédiatement ! */
            fresult = f_open(&fichier_vol, "VOL_DATA.CSV", FA_OPEN_APPEND | FA_WRITE);
            if (fresult == FR_OK)
            {
                f_write(&fichier_vol, buffer_sd, strlen(buffer_sd), &bytes_written);
                f_close(&fichier_vol);
            }

            /*Limiter l'angle envoyé au moteur entre -90° et +90° */
            float lacet_moteur = avion_lacet;
            if (lacet_moteur > 90.0f)
                lacet_moteur = 90.0f;
            if (lacet_moteur < -90.0f)
                lacet_moteur = -90.0f;

            /* Mapping : Angle (-90 à 90) -> Impulsion PWM (500us à 2500us) */
            float angle_servo = lacet_moteur + 90.0f;
            uint16_t impulsion_us = 500 + (uint16_t)(angle_servo * (2000.0f / 180.0f));
            TIM1->CCR1 = impulsion_us; /* Mise à jour physique du signal PWM */

            /* --- ETAPE 3 : AFFICHAGE ÉCRAN OLED --- */
            char texte_oled[32];
            ssd1306_Fill(Black); /* Effacement du buffer */

            /* Moitié Gauche : Texte de Télémétrie */
            ssd1306_SetCursor(0, 0);
            snprintf(texte_oled, sizeof(texte_oled), "Pr:%.0f", avion_pression);
            ssd1306_WriteString(texte_oled, Font_7x10, White);

            ssd1306_SetCursor(0, 13);
            snprintf(texte_oled, sizeof(texte_oled), "T:%.1f", avion_temperature);
            ssd1306_WriteString(texte_oled, Font_7x10, White);

            ssd1306_SetCursor(0, 26);
            snprintf(texte_oled, sizeof(texte_oled), "R:%.0f", -avion_roulis);
            ssd1306_WriteString(texte_oled, Font_7x10, White);

            ssd1306_SetCursor(0, 39);
            snprintf(texte_oled, sizeof(texte_oled), "P:%.0f", avion_tangage);
            ssd1306_WriteString(texte_oled, Font_7x10, White);

            ssd1306_SetCursor(0, 52);
            snprintf(texte_oled, sizeof(texte_oled), "Ya:%.0f", avion_lacet);
            ssd1306_WriteString(texte_oled, Font_7x10, White);

            /* Moitié Droite : Horizon Artificiel Dynamique */
            int cx = 96, cy = 32, r = 28;
            ssd1306_DrawCircle(cx, cy, r, White);        /* Cadran */
            ssd1306_Line(cx - 4, cy, cx + 4, cy, White); /* Repère fixe (Ailes) */
            ssd1306_Line(cx, cy, cx, cy - 3, White);     /* Repère fixe (Dérive) */

            /* Calcul de la ligne mobile (Horizon) selon Pitch et Roll */
            float pitch_offset = avion_tangage * 0.5f;
            if (pitch_offset > 24.0f)
                pitch_offset = 24.0f;
            if (pitch_offset < -24.0f)
                pitch_offset = -24.0f;

            float angle_rad = avion_roulis * 3.14159265f / 180.0f;
            int dx = (int)(24.0f * cos(angle_rad));
            int dy = (int)(24.0f * sin(angle_rad));

            ssd1306_Line(cx - dx, cy + (int)pitch_offset - dy, cx + dx, cy + (int)pitch_offset + dy, White);

            /* Envoi du buffer à l'écran */
            ssd1306_UpdateScreen();

            /* --- ETAPE 4 : GESTION DES ALARMES (LEDs) --- */
            /* Alerte si angle critique dépassé (> 40° ou < -40°) */
            if (avion_roulis > 40.0f || avion_roulis < -40.0f)
            {
                HAL_GPIO_WritePin(LED_ROULIS_GPIO_Port, LED_ROULIS_Pin, GPIO_PIN_SET);
            }
            else
            {
                HAL_GPIO_WritePin(LED_ROULIS_GPIO_Port, LED_ROULIS_Pin, GPIO_PIN_RESET);
            }

            if (avion_tangage > 40.0f || avion_tangage < -40.0f)
            {
                HAL_GPIO_WritePin(LED_TANGAGE_GPIO_Port, LED_TANGAGE_Pin, GPIO_PIN_SET);
            }
            else
            {
                HAL_GPIO_WritePin(LED_TANGAGE_GPIO_Port, LED_TANGAGE_Pin, GPIO_PIN_RESET);
            }
            uint16_t valeur_brute = ADC_BareMetal_Read();

            /* Calcul avec des flottants pour plus de précision */
            float tension_mv = ((float)valeur_brute * 3300.0f) / 4095.0f;
            float temperature_lm35 = tension_mv / 10.0f;

            printf("ADC Brut : %d | Tension : %.1f mV | Temp LM35 : %.1f C\r\n",
                   valeur_brute, tension_mv, temperature_lm35);

            /* --- VERIFICATION VISUELLE DU MOT ARINC --- */
            printf("Pression lue : %.1f hPa | Valeur entiere a envoyer : %d\r\n", avion_pression, (int)(avion_pression * 10));
            printf("Mot ARINC [ P | SSM |      Donnee (19 bits)     | SDI |  Label   ]\r\n");
            printf("Trame Bin : ");

            /* On lit les bits de gauche à droite (du bit 31 au bit 0) pour l'affichage */
            for (int i = 31; i >= 0; i--)
            {
                printf("%lu", (mot_arinc >> i) & 1);

                /* On ajoute des espaces visuels pour séparer les champs de la norme ARINC */
                if (i == 31 || i == 29 || i == 10 || i == 8)
                {
                    printf(" | ");
                }
            }
            printf("\r\n--------------------------------------------------------------\r\n");

            /* Clignotement de la LED verte intégrée à la carte pour montrer que tout tourne bien */
            HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
        }
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
    }
    /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /** Configure the main internal regulator output voltage
     */
    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
    {
        Error_Handler();
    }

    /** Configure LSE Drive Capability
     */
    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE | RCC_OSCILLATORTYPE_MSI;
    RCC_OscInitStruct.LSEState = RCC_LSE_ON;
    RCC_OscInitStruct.MSIState = RCC_MSI_ON;
    RCC_OscInitStruct.MSICalibrationValue = 0;
    RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
    RCC_OscInitStruct.PLL.PLLM = 1;
    RCC_OscInitStruct.PLL.PLLN = 40;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
    {
        Error_Handler();
    }

    /** Enable MSI Auto calibration
     */
    HAL_RCCEx_EnableMSIPLLMode();
}

/**
 * @brief I2C1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C1_Init(void)
{

    /* USER CODE BEGIN I2C1_Init 0 */

    /* USER CODE END I2C1_Init 0 */

    /* USER CODE BEGIN I2C1_Init 1 */

    /* USER CODE END I2C1_Init 1 */
    hi2c1.Instance = I2C1;
    hi2c1.Init.Timing = 0x00B10E24;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        Error_Handler();
    }

    /** Configure Analogue filter
     */
    if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
    {
        Error_Handler();
    }

    /** Configure Digital filter
     */
    if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
    {
        Error_Handler();
    }

    /** I2C Fast mode Plus enable
     */
    HAL_I2CEx_EnableFastModePlus(I2C_FASTMODEPLUS_I2C1);
    /* USER CODE BEGIN I2C1_Init 2 */

    /* USER CODE END I2C1_Init 2 */
}

/**
 * @brief SPI1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_SPI1_Init(void)
{

    /* USER CODE BEGIN SPI1_Init 0 */

    /* USER CODE END SPI1_Init 0 */

    /* USER CODE BEGIN SPI1_Init 1 */

    /* USER CODE END SPI1_Init 1 */
    /* SPI1 parameter configuration*/
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 7;
    hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
    /* USER CODE BEGIN SPI1_Init 2 */

    /* USER CODE END SPI1_Init 2 */
}

/**
 * @brief TIM1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM1_Init(void)
{

    /* USER CODE BEGIN TIM1_Init 0 */

    /* USER CODE END TIM1_Init 0 */

    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};
    TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

    /* USER CODE BEGIN TIM1_Init 1 */

    /* USER CODE END TIM1_Init 1 */
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 80 - 1;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = 20000 - 1;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
    {
        Error_Handler();
    }
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
    {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }
    sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
    sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
    sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
    sBreakDeadTimeConfig.DeadTime = 0;
    sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    sBreakDeadTimeConfig.BreakFilter = 0;
    sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
    sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
    sBreakDeadTimeConfig.Break2Filter = 0;
    sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
    {
        Error_Handler();
    }
    /* USER CODE BEGIN TIM1_Init 2 */

    /* USER CODE END TIM1_Init 2 */
    HAL_TIM_MspPostInit(&htim1);
}

/**
 * @brief TIM6 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM6_Init(void)
{

    /* USER CODE BEGIN TIM6_Init 0 */

    /* USER CODE END TIM6_Init 0 */

    TIM_MasterConfigTypeDef sMasterConfig = {0};

    /* USER CODE BEGIN TIM6_Init 1 */

    /* USER CODE END TIM6_Init 1 */
    htim6.Instance = TIM6;
    htim6.Init.Prescaler = 8000 - 1;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = 2000 - 1;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
    {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    /* USER CODE BEGIN TIM6_Init 2 */

    /* USER CODE END TIM6_Init 2 */
}

/**
 * @brief USART2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART2_UART_Init(void)
{

    /* USER CODE BEGIN USART2_Init 0 */

    /* USER CODE END USART2_Init 0 */

    /* USER CODE BEGIN USART2_Init 1 */

    /* USER CODE END USART2_Init 1 */
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }
    /* USER CODE BEGIN USART2_Init 2 */

    /* USER CODE END USART2_Init 2 */
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    /* USER CODE BEGIN MX_GPIO_Init_1 */

    /* USER CODE END MX_GPIO_Init_1 */

    /* GPIO Ports Clock Enable */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /*Configure GPIO pin Output Level */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1 | GPIO_PIN_4 | SD_CS_Pin, GPIO_PIN_RESET);

    /*Configure GPIO pin Output Level */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1 | LD3_Pin, GPIO_PIN_RESET);

    /*Configure GPIO pins : PA1 PA4 SD_CS_Pin */
    GPIO_InitStruct.Pin = GPIO_PIN_1 | GPIO_PIN_4 | SD_CS_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*Configure GPIO pins : PB0 PB1 LD3_Pin */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | LD3_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* USER CODE BEGIN MX_GPIO_Init_2 */

    /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* Variables globales pour la calibration mathématique du BMP280 */
uint8_t bmp_addr = 0xEC;
uint16_t dig_T1;
int16_t dig_T2, dig_T3;
uint16_t dig_P1;
int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
int32_t t_fine;

/**
 * @brief  Initialise et lit la mémoire morte (EEPROM) du BMP280
 */
void BMP280_Init(void)
{
    if (HAL_I2C_IsDeviceReady(&hi2c1, 0xEE, 2, 50) == HAL_OK)
        bmp_addr = 0xEE;

    /* Lecture des 24 octets de calibration d'usine */
    uint8_t calib[24];
    HAL_I2C_Mem_Read(&hi2c1, bmp_addr, 0x88, 1, calib, 24, 100); // lecture a partir du registre 0x88

    /* Décalage binaire (Shift) pour recomposer les variables sur 16 bits */
    dig_T1 = (calib[1] << 8) | calib[0];
    dig_T2 = (calib[3] << 8) | calib[2];
    dig_T3 = (calib[5] << 8) | calib[4];
    dig_P1 = (calib[7] << 8) | calib[6];
    dig_P2 = (calib[9] << 8) | calib[8];
    dig_P3 = (calib[11] << 8) | calib[10];
    dig_P4 = (calib[13] << 8) | calib[12];
    dig_P5 = (calib[15] << 8) | calib[14];
    dig_P6 = (calib[17] << 8) | calib[16];
    dig_P7 = (calib[19] << 8) | calib[18];
    dig_P8 = (calib[21] << 8) | calib[20];
    dig_P9 = (calib[23] << 8) | calib[22];

    /* Allumage du capteur en mode "Normal" (Prise de mesure continue) */
    uint8_t ctrl_meas = 0x27;
    HAL_I2C_Mem_Write(&hi2c1, bmp_addr, 0xF4, 1, &ctrl_meas, 1, 100);
}

/**
 * Lecture des données brutes et calculs de compensation Bosch
 */
void BMP280_Read(float *temp, float *pres)
{
    uint8_t data[6];


    /* Lecture en rafale (Burst Read) des 6 octets à partir du registre 0xF7.
     * Le HAL s'attend à une adresse sur 8 bits, on utilise donc directement bmp_addr */
    HAL_I2C_Mem_Read(&hi2c1, bmp_addr, 0xF7, 1, data, 6, 100);

    /* Les calculs suivants sont la formule officielle fournie par Bosch (Datasheet) */
    int32_t adc_P = (data[0] << 12) | (data[1] << 4) | (data[2] >> 4);
    int32_t adc_T = (data[3] << 12) | (data[4] << 4) | (data[5] >> 4);

    int32_t var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    t_fine = var1 + var2;
    *temp = ((t_fine * 5 + 128) >> 8) / 100.0f;

    int64_t p_var1 = ((int64_t)t_fine) - 128000;
    int64_t p_var2 = p_var1 * p_var1 * (int64_t)dig_P6;
    p_var2 = p_var2 + ((p_var1 * (int64_t)dig_P5) << 17);
    p_var2 = p_var2 + (((int64_t)dig_P4) << 35);
    p_var1 = ((p_var1 * p_var1 * (int64_t)dig_P3) >> 8) + ((p_var1 * (int64_t)dig_P2) << 12);
    p_var1 = (((((int64_t)1) << 47) + p_var1)) * ((int64_t)dig_P1) >> 33;
    if (p_var1 == 0)
        return;
    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - p_var2) * 3125) / p_var1;
    p_var1 = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    p_var2 = (((int64_t)dig_P8) * p) >> 19;
    p = ((p + p_var1 + p_var2) >> 8) + (((int64_t)dig_P7) << 4);
    *pres = (float)p / 25600.0f;
}

/**
 * @brief  Redirige la fonction printf vers le port série (Putty)
 */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

/**
 * @brief  Routine d'interruption du Timer 6
 * @note   S'exécute automatiquement quand le Timer arrive à 0.
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        flag_5Hz = 1; /* Lève le drapeau pour la boucle while(1) */
    }
}

/**
 * @brief  Lecture I2C "Sécurisée" (Remplace le Bare-Metal par le HAL)
 * @note   Utilise un Timeout de 100ms pour éviter le freeze si le capteur est débranché
 */

void delay_us(uint16_t us)
{
    for (volatile uint32_t i = 0; i < (us * 10); i++)
    {
        __NOP();
    }
}
uint32_t ARINC_Build_Word(float pression)
{
    uint32_t word = 0;

    // Label 256 (Octal) = 0xAE. Inversé= 0x75
    uint32_t label = 0x75;
    uint32_t sdi = 0;
    uint32_t ssm = 0;

    uint32_t data_val = (uint32_t)(pression * 10.0f);
    data_val = data_val & 0x7FFFF;

    // Assemblage du mot
    word = (label) | (sdi << 8) | (data_val << 10) | (ssm << 29);

    // calcule parité
    uint32_t nb_de_un = 0;
    uint32_t temp = word;
    while (temp > 0)
    {
        if (temp & 1)
            nb_de_un++;
        temp >>= 1;
    }
    // Si le nombre de '1' est pair, on allume le 32ème bit pour le rendre impair
    if ((nb_de_un % 2) == 0)
    {
        word |= (1 << 31);
    }

    return word;
}

void ARINC_Transmit(uint32_t word)
{
    // On lit les 32 cases du mot, une par une
    for (int i = 0; i < 32; i++)
    {
        uint8_t bit_actuel = (word >> i) & 1;

        if (bit_actuel == 1)
        {
            TX_A_HIGH();
            TX_B_LOW();
        }
        else
        {
            TX_A_LOW();
            TX_B_HIGH();
        }
        delay_us(40);

        // Etat Null=0
        TX_A_LOW();
        TX_B_LOW();
        delay_us(40);
    }
    /* Repos réglementaire entre deux messages ARINC */
    delay_us(350);
}
/**
 * @brief Initialisation de l'ADC1 sur la broche PA0 (Channel 5) sans le HAL
 */
void ADC_BareMetal_Init(void)
{
    /* 1. Activer l'horloge du port GPIOA et de l'ADC pour les allumer */
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->AHB2ENR |= RCC_AHB2ENR_ADCEN;

    /* On selectionne l'horloge systeme (SYSCLK = 11) pour l'ADC */
    RCC->CCIPR &= ~RCC_CCIPR_ADCSEL; /* On remet a zero par securite */
    RCC->CCIPR |= RCC_CCIPR_ADCSEL;  /* On met les bits a 11 pour qu'il tourne avec sysclock */

    /* 2. Configurer PA3 en mode Analogique */
    GPIOA->MODER |= GPIO_MODER_MODE3;

    ADC1->CR &= ~ADC_CR_DEEPPWD; // sortie du mode deep power down de l'adc car par defaut le constructeur le laisse ON pour economiser
    ADC1->CR |= ADC_CR_ADVREGEN; // alumage du regulateur

    // Attente de stabilisation du regulateur
    for (volatile int i = 0; i < 5000; i++)// volatille pour etre sur de ne pas etre zappé
    {
        __NOP();
    }

    ADC1->CR |= ADC_CR_ADCAL;// calibration de l'adc
    while ((ADC1->CR & ADC_CR_ADCAL) != 0)// je donne le temp pour qu'il ce calibre
    	;
    ADC1->ISR |= ADC_ISR_ADRDY;//ISR (Interrupt and Status Register) s'assurer que l'adc est pret
    ADC1->CR |= ADC_CR_ADEN;// allumer l'adc
    while ((ADC1->ISR & ADC_ISR_ADRDY) == 0)
        ;

    /* 6. Configuration de la conversion */
    /* On veut lire le Canal 8 (PA3) */
    ADC1->SQR1 = (8 << ADC_SQR1_SQ1_Pos);//Le registre SQR1 (Sequence Register) Les cases 6 à 10 forment un tiroir étiqueté "SQ1" on prend notre 8 et je le mets a la bonne position

    /* Longueur de la sequence : 1 seule conversion (L = 0) */
    ADC1->SQR1 &= ~ADC_SQR1_L; //&~ mettre a zero

    /* Temps d'echantillonnage maximal sur le Canal 8 */
    ADC1->SMPR1 |= (7 << ADC_SMPR1_SMP8_Pos); //le 7 Il dit "Laisse la porte ouverte suffisamment longtemps pour être absolument
    										//certain que la tension a eu le temps de s'équilibrer à la vraie valeur du capteur
}
/**
 * @brief Lance une conversion et retourne la valeur brute (0 à 4095)
 */
uint16_t ADC_BareMetal_Read(void)
{
    /* Lancer la conversion */
    ADC1->CR |= ADC_CR_ADSTART;

    /* Attendre la fin de la conversion (Drapeau EOC : End Of Conversion) */
    while ((ADC1->ISR & ADC_ISR_EOC) == 0)
        ;

    /* Lire et retourner le résultat contenu dans le Data Register */
    return ADC1->DR;
}
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1)
    {
    }
    /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
