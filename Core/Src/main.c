/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "flash_if.h"
#include "flash_layout.h"
#include "ota.h"
#include "ota_parser.h"
#include "ring_buffer.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FLASH_APP_START_ADDRESS SLOT_A_ADDRESS
#if (FLASH_APP_START_ADDRESS == SLOT_A_ADDRESS)
#define BLINK_DELAY 100

#define SAVE_METADATA() do { \
	meta.crc_of_metadata = HAL_CRC_Calculate(&hcrc, \
		(uint32_t*)&meta, \
		(sizeof(OtaMetadata_t) - sizeof(uint32_t)) / 4); \
	FLASH_IF_Erase(OTA_METADATA_ADDRESS, sizeof(OtaMetadata_t)); \
	FLASH_IF_Write(OTA_METADATA_ADDRESS, (uint8_t*)&meta, sizeof(OtaMetadata_t)); \
} while(0)

#elif (FLASH_APP_START_ADDRESS == SLOT_B_ADDRESS)
#define BLINK_DELAY 1000
#else
#define  BLINK_DELAY 2000
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CRC_HandleTypeDef hcrc;

I2C_HandleTypeDef hi2c1;

I2S_HandleTypeDef hi2s3;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
#define DWT_CTRL    (*(volatile uint32_t*)0xE0001000)
extern void SEGGER_UART_init(U32 baud);
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2S3_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_CRC_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static OtaParser_t s_ota_parser;
static OtaState_t s_ota_state;
static OtaFrame_t s_ota_frame;
static void OtaParseFrameTask(void *parameters);
static void OtaManagerTask(void *parameters);
RingBuffer_t uartRxRingBuffer;
uint8_t uartRxByte;
TaskHandle_t otaParseFrameTaskHandle;
TaskHandle_t otaManageTaskHandle;

QueueHandle_t xOtaFrameQueue;
void OtaUart_Init(UART_HandleTypeDef *huart) {
	HAL_UART_Receive_IT(huart, &uartRxByte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	traceISR_ENTER();
	if (huart->Instance == huart3.Instance) {

		RingBuffer_Push(&uartRxRingBuffer, uartRxByte);
		if (otaParseFrameTaskHandle != NULL) {
			vTaskNotifyGiveFromISR(otaParseFrameTaskHandle,
					&xHigherPriorityTaskWoken);
		}
		HAL_UART_Receive_IT(&huart3, &uartRxByte, 1);
		portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
	}
	traceISR_EXIT();
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void WriteMetadata(uint32_t address) {
	OtaMetadata_t meta;
	memset(&meta, 0, sizeof(meta));
	meta.magic = OTA_METADATA_MAGIC;

	meta.ota_state = OTA_STATE_IDLE;

	meta.active_slot = BOOT_SLOT_A;

	meta.update_slot = BOOT_SLOT_A;

	meta.crc_of_metadata = HAL_CRC_Calculate(&hcrc, (uint32_t*) &meta,
			(sizeof(OtaMetadata_t) - sizeof(meta.crc_of_metadata)) / 4);
	FLASH_IF_Erase(address, sizeof(OtaMetadata_t));

	FLASH_IF_Write(address, (uint8_t*) &meta, sizeof(OtaMetadata_t));
}

static uint32_t GetSlotAddress(BootSlot_t slot);
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

	/* USER CODE BEGIN 1 */
	SCB->VTOR = SLOT_A_ADDRESS;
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
	MX_I2S3_Init();
	MX_SPI1_Init();
	MX_USART3_UART_Init();
	MX_CRC_Init();
	MX_USART2_UART_Init();
	/* USER CODE BEGIN 2 */
	//CYCLCNT enable
	DWT_CTRL |= (1 << 0);
	SEGGER_SYSVIEW_Conf();
	SEGGER_UART_init(500000);
	xOtaFrameQueue = xQueueCreate(10, sizeof(OtaFrame_t));
	configASSERT(xOtaFrameQueue != NULL);
	BaseType_t status = xTaskCreate(OtaParseFrameTask, "OTA Parse Task", 1024, NULL, 3,
			&otaParseFrameTaskHandle);
	status = xTaskCreate(OtaManagerTask, "OTA Process Frame Task", 512,
	NULL, 3, &otaManageTaskHandle);

	configASSERT(status == pdPASS);
	vTaskStartScheduler();
	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1) {
		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
	}
	/* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

	/** Configure the main internal regulator output voltage
	 */
	__HAL_RCC_PWR_CLK_ENABLE();
	__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
	RCC_OscInitStruct.HSEState = RCC_HSE_ON;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
	RCC_OscInitStruct.PLL.PLLM = 8;
	RCC_OscInitStruct.PLL.PLLN = 336;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
	RCC_OscInitStruct.PLL.PLLQ = 7;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
		Error_Handler();
	}
}

/**
 * @brief CRC Initialization Function
 * @param None
 * @retval None
 */
static void MX_CRC_Init(void) {

	/* USER CODE BEGIN CRC_Init 0 */

	/* USER CODE END CRC_Init 0 */

	/* USER CODE BEGIN CRC_Init 1 */

	/* USER CODE END CRC_Init 1 */
	hcrc.Instance = CRC;
	if (HAL_CRC_Init(&hcrc) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN CRC_Init 2 */

	/* USER CODE END CRC_Init 2 */

}

/**
 * @brief I2C1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C1_Init(void) {

	/* USER CODE BEGIN I2C1_Init 0 */

	/* USER CODE END I2C1_Init 0 */

	/* USER CODE BEGIN I2C1_Init 1 */

	/* USER CODE END I2C1_Init 1 */
	hi2c1.Instance = I2C1;
	hi2c1.Init.ClockSpeed = 100000;
	hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN I2C1_Init 2 */

	/* USER CODE END I2C1_Init 2 */

}

/**
 * @brief I2S3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2S3_Init(void) {

	/* USER CODE BEGIN I2S3_Init 0 */

	/* USER CODE END I2S3_Init 0 */

	/* USER CODE BEGIN I2S3_Init 1 */

	/* USER CODE END I2S3_Init 1 */
	hi2s3.Instance = SPI3;
	hi2s3.Init.Mode = I2S_MODE_MASTER_TX;
	hi2s3.Init.Standard = I2S_STANDARD_PHILIPS;
	hi2s3.Init.DataFormat = I2S_DATAFORMAT_16B;
	hi2s3.Init.MCLKOutput = I2S_MCLKOUTPUT_ENABLE;
	hi2s3.Init.AudioFreq = I2S_AUDIOFREQ_96K;
	hi2s3.Init.CPOL = I2S_CPOL_LOW;
	hi2s3.Init.ClockSource = I2S_CLOCK_PLL;
	hi2s3.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
	if (HAL_I2S_Init(&hi2s3) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN I2S3_Init 2 */

	/* USER CODE END I2S3_Init 2 */

}

/**
 * @brief SPI1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_SPI1_Init(void) {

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
	hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
	hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
	hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
	hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
	hspi1.Init.CRCPolynomial = 10;
	if (HAL_SPI_Init(&hspi1) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN SPI1_Init 2 */

	/* USER CODE END SPI1_Init 2 */

}

/**
 * @brief USART2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART2_UART_Init(void) {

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
	if (HAL_UART_Init(&huart2) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART2_Init 2 */

	/* USER CODE END USART2_Init 2 */

}

/**
 * @brief USART3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART3_UART_Init(void) {

	/* USER CODE BEGIN USART3_Init 0 */

	/* USER CODE END USART3_Init 0 */

	/* USER CODE BEGIN USART3_Init 1 */

	/* USER CODE END USART3_Init 1 */
	huart3.Instance = USART3;
	huart3.Init.BaudRate = 115200;
	huart3.Init.WordLength = UART_WORDLENGTH_8B;
	huart3.Init.StopBits = UART_STOPBITS_1;
	huart3.Init.Parity = UART_PARITY_NONE;
	huart3.Init.Mode = UART_MODE_TX_RX;
	huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart3.Init.OverSampling = UART_OVERSAMPLING_16;
	if (HAL_UART_Init(&huart3) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART3_Init 2 */

	/* USER CODE END USART3_Init 2 */

}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
	GPIO_InitTypeDef GPIO_InitStruct = { 0 };
	/* USER CODE BEGIN MX_GPIO_Init_1 */

	/* USER CODE END MX_GPIO_Init_1 */

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOE_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOH_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(CS_I2C_SPI_GPIO_Port, CS_I2C_SPI_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(OTG_FS_PowerSwitchOn_GPIO_Port, OTG_FS_PowerSwitchOn_Pin,
			GPIO_PIN_SET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOD, LED_GREEN_Pin | Audio_RST_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pin : CS_I2C_SPI_Pin */
	GPIO_InitStruct.Pin = CS_I2C_SPI_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(CS_I2C_SPI_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : OTG_FS_PowerSwitchOn_Pin */
	GPIO_InitStruct.Pin = OTG_FS_PowerSwitchOn_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(OTG_FS_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : PDM_OUT_Pin */
	GPIO_InitStruct.Pin = PDM_OUT_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
	HAL_GPIO_Init(PDM_OUT_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : B1_Pin */
	GPIO_InitStruct.Pin = B1_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : BOOT1_Pin */
	GPIO_InitStruct.Pin = BOOT1_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(BOOT1_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : CLK_IN_Pin */
	GPIO_InitStruct.Pin = CLK_IN_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
	HAL_GPIO_Init(CLK_IN_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pins : LED_GREEN_Pin Audio_RST_Pin */
	GPIO_InitStruct.Pin = LED_GREEN_Pin | Audio_RST_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

	/*Configure GPIO pin : VBUS_FS_Pin */
	GPIO_InitStruct.Pin = VBUS_FS_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(VBUS_FS_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pins : OTG_FS_ID_Pin OTG_FS_DM_Pin OTG_FS_DP_Pin */
	GPIO_InitStruct.Pin = OTG_FS_ID_Pin | OTG_FS_DM_Pin | OTG_FS_DP_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/*Configure GPIO pin : OTG_FS_OverCurrent_Pin */
	GPIO_InitStruct.Pin = OTG_FS_OverCurrent_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(OTG_FS_OverCurrent_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : MEMS_INT2_Pin */
	GPIO_InitStruct.Pin = MEMS_INT2_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(MEMS_INT2_GPIO_Port, &GPIO_InitStruct);

	/* USER CODE BEGIN MX_GPIO_Init_2 */

	/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

static void OtaParseFrameTask(void *parameters) {
	SEGGER_SYSVIEW_PrintfTarget("OTA Parse task\r\n");
	otaParseFrameTaskHandle = xTaskGetCurrentTaskHandle();
	OtaUart_Init(&huart3);
	OtaParser_Init(&s_ota_parser);

	uint8_t rx_byte = 0;
	OtaFrame_t completed_frame;

	while (1) {
		ulTaskNotifyTake(pdFALSE, portMAX_DELAY);
		while (RingBuffer_Pop(&uartRxRingBuffer, &rx_byte)) {
			if (OtaParser_FeedByte(&s_ota_parser, rx_byte, &completed_frame)) {
				if (xQueueSendToBack(xOtaFrameQueue, &completed_frame,
						0) != pdTRUE) {
					SEGGER_SYSVIEW_PrintfTarget(
							"[OTA Error] Queue Full! Drop Seq %d\r\n",
							completed_frame.sequence);
				}
			}
		}
	}
}

static bool Ota_SendResponse(UART_HandleTypeDef *huart, OtaCmd_t cmd,
		uint16_t seq) {
	uint8_t cmd_rsp[OTA_COMMAND_RESPONSE_SIZE];
	uint16_t cmd_rsp_len;
	if (!OTA_EncodeCommand(cmd, seq, cmd_rsp, &cmd_rsp_len))
		return false;
	if (HAL_UART_Transmit(huart, cmd_rsp, cmd_rsp_len, 100) != HAL_OK)
		return false;
	return true;
}

static uint32_t GetSlotAddress(BootSlot_t slot) {
	return (slot == BOOT_SLOT_A) ? SLOT_A_ADDRESS : SLOT_B_ADDRESS;
}

static void OtaManagerTask(void *parameters) {
	otaManageTaskHandle = xTaskGetCurrentTaskHandle();
	OtaMetadata_t meta;
	memset(&meta, 0, sizeof(meta));
	memcpy(&meta, (void*) OTA_METADATA_ADDRESS, sizeof(OtaMetadata_t));
	if (meta.ota_state == OTA_STATE_APPLYING) {
		meta.ota_state = OTA_STATE_IDLE;
		meta.chunk_count = 0;
		meta.boot_attempt_count = 0;
		meta.fw_version_active = meta.fw_version_new;
		meta.active_slot = meta.update_slot;
		SAVE_METADATA();
	}
	s_ota_state = meta.ota_state;
	while (1) {

		if (xQueueReceive(xOtaFrameQueue, &s_ota_frame,
		portMAX_DELAY) != pdFALSE) {
			SEGGER_SYSVIEW_PrintfTarget(
					"[OTA Frame] command: %s sequnce %d\r\n",
					OTA_CmdToString(s_ota_frame.command), s_ota_frame.sequence);
			OtaMetadata_t meta;
			memset(&meta, 0, sizeof(meta));
			memcpy(&meta, (void*) OTA_METADATA_ADDRESS, sizeof(OtaMetadata_t));
			switch (s_ota_state) {
			case OTA_STATE_IDLE:
				if (s_ota_frame.command == CMD_OTA_REQUEST) {
					Ota_SendResponse(&huart3, CMD_OTA_ACK,
							s_ota_frame.sequence);
					s_ota_state = OTA_STATE_REQUESTED;
				}
				break;
			case OTA_STATE_REQUESTED:
				if (s_ota_frame.command == CMD_OTA_HEADER) {
					// validate header
					if (s_ota_frame.length != sizeof(OtaHeader_t)) {
						SEGGER_SYSVIEW_PrintfTarget(
								"[OTA_STATE_REQUESTED] Header length not match");
						Ota_SendResponse(&huart3, CMD_OTA_HEADER_NOT_VALID,
								s_ota_frame.sequence);
						continue;
					}
					OtaHeader_t new_header;
					memcpy(&new_header, s_ota_frame.payload,
							s_ota_frame.length);
					if (new_header.fw_size > FIRMWARE_SIZE) {
						SEGGER_SYSVIEW_PrintfTarget(
								"[OTA_STATE_REQUESTED] new firmware size exceed %d",
								FIRMWARE_SIZE);
						Ota_SendResponse(&huart3, CMD_OTA_HEADER_NOT_VALID,
								s_ota_frame.sequence);
						continue;
					}
					// erase another slot
					BootSlot_t new_active_slot;
					if (meta.active_slot == BOOT_SLOT_A) {
						uint32_t slot_adress_need_erase = SLOT_B_ADDRESS;
						new_active_slot = BOOT_SLOT_B;
						FLASH_IF_Erase(slot_adress_need_erase,
						FIRMWARE_SIZE);
					} else {
						uint32_t slot_adress_need_erase = SLOT_A_ADDRESS;
						new_active_slot = BOOT_SLOT_A;
						FLASH_IF_Erase(slot_adress_need_erase,
						FIRMWARE_SIZE);
					}

					// write metadata
					meta.total_chunks = new_header.total_chunks;
					meta.firmware_size = new_header.fw_size;
					meta.update_slot = new_active_slot;
					meta.crc32_expected = new_header.crc32_fw;
					meta.fw_version_new = new_header.fw_version;
					memcpy(meta.sha256, new_header.sha256, 32);
					SAVE_METADATA();
					// send CMD_OTA_ACK
					Ota_SendResponse(&huart3, CMD_OTA_ACK,
							s_ota_frame.sequence);
					s_ota_state = OTA_STATE_RECEIVING;
				}
				break;
			case OTA_STATE_RECEIVING:
				if (s_ota_frame.command == CMD_OTA_COMPLETE) {
					if (meta.crc32_calculated == meta.crc32_expected) {
						s_ota_state = OTA_STATE_VERIFIED;
						Ota_SendResponse(&huart3, CMD_OTA_VERIFY_OK,
								s_ota_frame.sequence);
					} else {
						s_ota_state = OTA_STATE_REQUESTED;
						Ota_SendResponse(&huart3, CMD_OTA_VERIFY_FAIL,
								s_ota_frame.sequence);
					}

				} else if (s_ota_frame.command == CMD_OTA_CHUNK) {
					// receive chunks, write flash
					OtaChunk_t chunk;
					memcpy(&chunk, s_ota_frame.payload, s_ota_frame.length);

					if (chunk.chunk_count == 0 || chunk.fw_len == 0)
						Ota_SendResponse(&huart3, CMD_OTA_CHUNK_NAK,
								s_ota_frame.sequence);

					uint16_t check_crc_len = sizeof(chunk.fw_len)
							+ sizeof(chunk.chunk_count) + chunk.fw_len;
					if (OTA_CheckCrc16((uint8_t*) &chunk, check_crc_len,
							chunk.crc16)) {
						uint32_t slot_address = GetSlotAddress(
								meta.update_slot);
						FLASH_IF_Write(slot_address + meta.bytes_received,
								chunk.fw_bytes, chunk.fw_len);
						meta.bytes_received += chunk.fw_len;
						if (chunk.chunk_count - meta.chunk_count > 1) {
							// TODO: send request resend chunk with (meta.chunk_count + 1)
							continue;
						}
						meta.chunk_count++;

						// update CRC rolling
						if (chunk.chunk_count == 1) {
							// first chunk
							meta.crc32_calculated = OTA_Crc32Init();
							meta.crc32_calculated = OTA_Crc32Update(
									meta.crc32_calculated, chunk.fw_bytes,
									chunk.fw_len);
						} else if (chunk.chunk_count == meta.total_chunks) {
							// last chunk
							OTA_Crc32Update(meta.crc32_calculated,
									chunk.fw_bytes, chunk.fw_len);
							meta.crc32_calculated = OTA_Crc32Final(
									meta.crc32_calculated);
						} else {
							meta.crc32_calculated = OTA_Crc32Update(
									meta.crc32_calculated, chunk.fw_bytes,
									chunk.fw_len);
						}

						// timeout wdt each chunk
						SAVE_METADATA();
						Ota_SendResponse(&huart3, CMD_OTA_CHUNK_ACK,
								s_ota_frame.sequence);

					} else {
						// NAK + request resend if CRC error
						Ota_SendResponse(&huart3, CMD_OTA_CHUNK_NAK,
								s_ota_frame.sequence);
					}

				}

				break;
			case OTA_STATE_VERIFIED:
				if (s_ota_frame.command == CMD_OTA_APPLY) {
					meta.boot_attempt_count = 0;
					meta.ota_state = OTA_STATE_APPLYING;
					SAVE_METADATA();
					NVIC_SystemReset();
				}
				break;
			default:
				break;
			}
		}
	}
}
/* USER CODE END 4 */

/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM6 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	/* USER CODE BEGIN Callback 0 */

	/* USER CODE END Callback 0 */
	if (htim->Instance == TIM6) {
		HAL_IncTick();
	}
	/* USER CODE BEGIN Callback 1 */

	/* USER CODE END Callback 1 */
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
	/* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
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
