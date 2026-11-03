/*****************************************************************
 * File Name          : PMW3901.c
 * Author             : Tinta T.
 * Version            : V1.0.0
 * Date               : 2026/05/24
 * Description        : Driver for PMW3901 optical flow sensor
 * Sources            : Datasheet: https://www.pixart.com/_getfs.php?tb=product&id=44&fs=ck2_fs_en  
 *                    : https://github.com/bitcraze/crazyflie-firmware/blob/master/src/drivers/interface/pmw3901.h
 *                    : https://github.com/bitcraze/crazyflie-firmware/blob/master/src/drivers/src/pmw3901.c
 *                    : https://github.com/PX4/PX4-Autopilot/blob/main/src/drivers/optical_flow/pmw3901/PMW3901.cpp
 *                    : https://github.com/bitcraze/Bitcraze_PMW3901
*****************************************************************/

/* Includes */
#include "PMW3901.h"
#include <math.h>

/*###########################################################################################################################################################*/
/* Private functions - used to manipulate pin states and SPI bus */

// Reset CS pin
static inline void pmw_cs_low(s_PMW3901 *dev)
{
    HAL_GPIO_WritePin(dev->pinout.CS_Port, dev->pinout.CS_Pin, GPIO_PIN_RESET);
}

// Set CS pin
static inline void pmw_cs_high(s_PMW3901 *dev)
{
    HAL_GPIO_WritePin(dev->pinout.CS_Port, dev->pinout.CS_Pin, GPIO_PIN_SET);
}

// Reset RST pin
static inline void pmw_reset_low(s_PMW3901 *dev)
{
    if (dev->pinout.RST_Port != NULL)
    {
        HAL_GPIO_WritePin(dev->pinout.RST_Port, dev->pinout.RST_Pin, GPIO_PIN_RESET);
    }
}

// Set RST pin
static inline void pmw_reset_high(s_PMW3901 *dev)
{
    if (dev->pinout.RST_Port != NULL)
    {
        HAL_GPIO_WritePin(dev->pinout.RST_Port, dev->pinout.RST_Pin, GPIO_PIN_SET);
    }
}

// Send and receive data over SPI
static inline uint8_t pmw_spi_txrx(s_PMW3901 *dev, uint8_t byte)
{
    uint8_t rx = 0;

    if (HAL_SPI_TransmitReceive(dev->pinout.SPIx, &byte, &rx, 1, HAL_MAX_DELAY) != HAL_OK)
    {
		dev->spi_transaction_error = 1U;
		dev->spi_error_counter++;
        return 0xFF;
    }

    return rx;
}

// Delay used in driver
static inline void pmw_delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);

    while ((DWT->CYCCNT - start) < ticks);
}



/*###########################################################################################################################################################*/
/* Low-level functions */

/*********************************************************************
 * @fn      PMW3901_pin_config
 *
 * @param   *dev: pointer to device struct
 * @param   *SPIx: pointer to SPI peripheral
 * @param   *cs_port: pointer to chip select port
 * @param   cs_pin: chip select pin number
 * @param   *rst_port: pointer to reset port
 * @param   rst_pin: reset pin number
 * @param   *rst_port: pointer to chip enable port
 * @param   rst_pin: chip enable pin number
 *
 * @brief   Set SPI and CS/RST pins to a device struct
 *
 * @return  None
 */
void PMW3901_pin_config(s_PMW3901 *dev,
                        SPI_HandleTypeDef *SPIx,
                        GPIO_TypeDef *cs_port,
                        uint16_t cs_pin,
                        GPIO_TypeDef *rst_port,
                        uint16_t rst_pin,
                        GPIO_TypeDef *mot_port,
                        uint16_t mot_pin)
{
    if (dev == NULL)
    {
        return;
    }

    memset(dev, 0, sizeof(*dev));

    dev->pinout.SPIx     = SPIx;
    dev->pinout.CS_Port  = cs_port;
    dev->pinout.CS_Pin   = cs_pin;
    dev->pinout.RST_Port = rst_port;
    dev->pinout.RST_Pin  = rst_pin;
    dev->pinout.MOT_Port = mot_port;
    dev->pinout.MOT_Pin  = mot_pin;

    pmw_cs_high(dev);
    pmw_reset_high(dev);
}



/*********************************************************************
 * @fn      PMW3901_SPI_Write
 *
 * @param   *dev: device struct
 * @param   *tx: pointer to data for transmition
 * @param   len: lenght of data to tansmit
 *
 * @brief   Write/send raw bytes
 *          Discarding RX bytes
 *
 * @return  0 OK, 1 NOK
 */
uint8_t PMW3901_SPI_Write(s_PMW3901 *dev, const uint8_t *tx, uint16_t len)
{
    if (dev == NULL || tx == NULL || len == 0U)
    {
        return PMW3901_ERR_NULL;
    }

    pmw_cs_low(dev);
	dev->spi_transaction_error = 0U;

    for (uint16_t i = 0; i < len; i++)
    {
        (void)pmw_spi_txrx(dev, tx[i]);
    }

    pmw_cs_high(dev);

	return dev->spi_transaction_error ? PMW3901_ERR_SPI : PMW3901_OK;
}



/*********************************************************************
 * @fn      PMW3901_SPI_Read
 *
 * @param   *dev: device struct
 * @param   *rx: pointer to received data (where to save data)
 * @param   len: lenght of data that will be reveived
 * @param   fill_byte: NOP (send NOP data just to get response)
 *
 * @brief   Read raw bytes
 *
 * @return  0 OK, 1 NOK
 */
uint8_t PMW3901_SPI_Read(s_PMW3901 *dev, uint8_t *rx, uint16_t len, uint8_t fill_byte)
{
    if (dev == NULL || rx == NULL || len == 0U)
    {
        return PMW3901_ERR_NULL;
    }

    pmw_cs_low(dev);
	dev->spi_transaction_error = 0U;

    for (uint16_t i = 0; i < len; i++)
    {
        rx[i] = pmw_spi_txrx(dev, fill_byte);
    }

    pmw_cs_high(dev);

	return dev->spi_transaction_error ? PMW3901_ERR_SPI : PMW3901_OK;
}



/*********************************************************************
 * @fn      PMW3901_SPI_Transceive
 *
 * @param   *dev: device struct
 * @param   *tx: pointer to data you want to transmit
 * @param   *rx: pointer to location you want to save received data
 * @param   len: lenght of transmited data
 *
 * @brief   Send and receive data from the device
 *
 * @return  0 OK, 1 NOK
 */
uint8_t PMW3901_SPI_Transceive(s_PMW3901 *dev, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    if (dev == NULL || tx == NULL || rx == NULL || len == 0U)
    {
        return PMW3901_ERR_NULL;
    }

    pmw_cs_low(dev);
	dev->spi_transaction_error = 0U;

    for (uint16_t i = 0; i < len; i++)
    {
        rx[i] = pmw_spi_txrx(dev, tx[i]);
    }

    pmw_cs_high(dev);

	return dev->spi_transaction_error ? PMW3901_ERR_SPI : PMW3901_OK;
}



/*********************************************************************
 * @fn      PMW3901_ReadRegister
 *
 * @param   *dev: device struct
 * @param   reg: register value you want to read
 * @param   *value: pointer to returned value
 * @param   *status_out: pointer to returned value of device status
 *
 * @brief   Read one register
 *
 * @return  0 OK, 1 NOK
 */
uint8_t PMW3901_ReadRegister(s_PMW3901 *dev, uint8_t reg, uint8_t *value)
{
    if (dev == NULL || value == NULL)
    {
        return PMW3901_ERR_NULL;
    }

    pmw_cs_low(dev);
	dev->spi_transaction_error = 0U;

    (void)pmw_spi_txrx(dev, reg & PMW3901_READ_MASK);
    pmw_delay_us(PMW3901_TSRAD_US);

    *value = pmw_spi_txrx(dev, PMW3901_SPI_DUMMY);

    pmw_cs_high(dev);
    pmw_delay_us(PMW3901_TSRR_US);

	return dev->spi_transaction_error ? PMW3901_ERR_SPI : PMW3901_OK;
}



/*********************************************************************
 * @fn      PMW3901_WriteRegister
 *
 * @param   *dev: device struct
 * @param   reg: register value you want to read
 * @param   value: value you want to send
 * @param   *status_out: pointer to returned value of device status
 *
 * @brief   Write one register
 *
 * @return  0 OK, 1 NOK
 */
uint8_t PMW3901_WriteRegister(s_PMW3901 *dev, uint8_t reg, uint8_t value)
{
    if (dev == NULL)
    {
        return PMW3901_ERR_NULL;
    }

    pmw_cs_low(dev);
	dev->spi_transaction_error = 0U;

    // Small NCS -> SCLK margin
    pmw_delay_us(1);

    (void)pmw_spi_txrx(dev, reg | PMW3901_WRITE_MASK);
    (void)pmw_spi_txrx(dev, value);

    // delay must be BEFORE NCS goes high, Bitcraze uses 50 us here.
    pmw_delay_us(50);

    pmw_cs_high(dev);

    // Delay before following SPI command
    pmw_delay_us(PMW3901_TSWW_US);

	return dev->spi_transaction_error ? PMW3901_ERR_SPI : PMW3901_OK;
}

/*###########################################################################################################################################################*/
/* API functions */


/*********************************************************************
 * @fn      PMW3901_Reset
 *
 * @param   *dev: device struct
 *
 * @brief   Reset device
 *
 * @return  0 OK, 1 NOK
 */
void PMW3901_Reset(s_PMW3901 *dev)
{
    if (dev == NULL)
    {
        return;
    }

    pmw_cs_high(dev);

    pmw_reset_low(dev);
    HAL_Delay(1);
    pmw_reset_high(dev);

    HAL_Delay(PMW3901_RESET_DELAY_MS);
}



/*********************************************************************
 * @fn      PMW3901_ReadProductId
 *
 * @param   *dev: device struct
 *
 * @brief   Read device product id
 *
 * @return  0 OK, 1 NOK
 */
uint8_t PMW3901_ReadProductId(s_PMW3901 *dev)
{
    if (dev == NULL)
    {
        return PMW3901_ERR_NULL;
    }

    return PMW3901_ReadRegister(dev, PMW3901_REG_PRODUCT_ID, &dev->product_id);
}



/*********************************************************************
 * @fn      PMW3901_init
 *
 * @param   *dev: device struct
 *
 * @brief	Device inicialization
 *
 * @return  0 OK, 1 NOK
 */
uint8_t PMW3901_init(s_PMW3901 *dev)
{
    uint8_t id = 0;
    uint8_t rev = 0;
    uint8_t tmp = 0;

    if (dev == NULL)
    {
        return PMW3901_ERR_NULL;
    }

    pmw_gyro_reset(&dev->gyro_interval);

    pmw_cs_high(dev);
    PMW3901_Reset(dev);

    // Software reset / power-up reset
    PMW3901_WriteRegister(dev, PMW3901_REG_POWER_UP_RESET, 0x5AU);
    HAL_Delay(20);

    // Clear motion and delta registers after power-up reset.
    for (uint8_t reg = PMW3901_REG_MOTION; reg <= PMW3901_REG_DELTA_Y_H; reg++)
    {
        PMW3901_ReadRegister(dev, reg, &tmp);
    }

    PMW3901_ReadRegister(dev, PMW3901_REG_PRODUCT_ID, &id);
    PMW3901_ReadRegister(dev, PMW3901_REG_REVISION_ID, &rev);

    dev->product_id = id;
    dev->revision_id = rev;

    if (id != PMW3901_PRODUCT_ID)
    {
        return PMW3901_ERR_ID;
    }


    /* WARNING!!!
     * PixArt PMW3901 initialization magic register sequence
     * Without that sequence many PMW3901 modules will return ID correctly
     * but motion data may not work correctly.
     */
#ifdef PIXART_INIT
    uint8_t c1 = 0;
    uint8_t c2 = 0;

    PMW3901_WriteRegister(dev, 0x7F, 0x00);
    PMW3901_WriteRegister(dev, 0x55, 0x01);
    PMW3901_WriteRegister(dev, 0x50, 0x07);
    PMW3901_WriteRegister(dev, 0x7F, 0x0E);
    PMW3901_WriteRegister(dev, 0x43, 0x10);
    PMW3901_ReadRegister(dev, 0x67, &tmp);
    PMW3901_WriteRegister(dev, 0x48, (tmp & 0x80U) ? 0x04 : 0x02);
    PMW3901_WriteRegister(dev, 0x7F, 0x00);
    PMW3901_WriteRegister(dev, 0x51, 0x7B);
    PMW3901_WriteRegister(dev, 0x50, 0x00);
    PMW3901_WriteRegister(dev, 0x55, 0x00);
    PMW3901_WriteRegister(dev, 0x7F, 0x0E);
    PMW3901_ReadRegister(dev, 0x73, &tmp);

    if (tmp == 0x00U)
    {
        PMW3901_ReadRegister(dev, 0x70, &c1);
        PMW3901_ReadRegister(dev, 0x71, &c2);

        c1 = (c1 <= 28U) ? (uint8_t)(c1 + 14U) : (uint8_t)(c1 + 11U);
        if (c1 > 0x3FU) c1 = 0x3FU;
        c2 = (uint8_t)(((uint16_t)c2 * 45U) / 100U);

        PMW3901_WriteRegister(dev, 0x7F, 0x00);
        PMW3901_WriteRegister(dev, 0x61, 0xAD);
        PMW3901_WriteRegister(dev, 0x51, 0x70);
        PMW3901_WriteRegister(dev, 0x7F, 0x0E);
        PMW3901_WriteRegister(dev, 0x70, c1);
        PMW3901_WriteRegister(dev, 0x71, c2);
    }

    PMW3901_WriteRegister(dev, 0x7F, 0x00);
    PMW3901_WriteRegister(dev, 0x61, 0xAD);
    PMW3901_WriteRegister(dev, 0x7F, 0x03);
    PMW3901_WriteRegister(dev, 0x40, 0x00);
    PMW3901_WriteRegister(dev, 0x7F, 0x05);
    PMW3901_WriteRegister(dev, 0x41, 0xB3);
    PMW3901_WriteRegister(dev, 0x43, 0xF1);
    PMW3901_WriteRegister(dev, 0x45, 0x14);
    PMW3901_WriteRegister(dev, 0x5B, 0x32);
    PMW3901_WriteRegister(dev, 0x5F, 0x34);
    PMW3901_WriteRegister(dev, 0x7B, 0x08);
    PMW3901_WriteRegister(dev, 0x7F, 0x06);
    PMW3901_WriteRegister(dev, 0x44, 0x1B);
    PMW3901_WriteRegister(dev, 0x40, 0xBF);
    PMW3901_WriteRegister(dev, 0x4E, 0x3F);
    PMW3901_WriteRegister(dev, 0x7F, 0x08);
    PMW3901_WriteRegister(dev, 0x65, 0x20);
    PMW3901_WriteRegister(dev, 0x6A, 0x18);
    PMW3901_WriteRegister(dev, 0x7F, 0x09);
    PMW3901_WriteRegister(dev, 0x4F, 0xAF);
    PMW3901_WriteRegister(dev, 0x5F, 0x40);
    PMW3901_WriteRegister(dev, 0x48, 0x80);
    PMW3901_WriteRegister(dev, 0x49, 0x80);
    PMW3901_WriteRegister(dev, 0x57, 0x77);
    PMW3901_WriteRegister(dev, 0x60, 0x78);
    PMW3901_WriteRegister(dev, 0x61, 0x78);
    PMW3901_WriteRegister(dev, 0x62, 0x08);
    PMW3901_WriteRegister(dev, 0x63, 0x50);
    PMW3901_WriteRegister(dev, 0x7F, 0x0A);
    PMW3901_WriteRegister(dev, 0x45, 0x60);
    PMW3901_WriteRegister(dev, 0x7F, 0x00);
    PMW3901_WriteRegister(dev, 0x4D, 0x11);
    PMW3901_WriteRegister(dev, 0x55, 0x80);
    PMW3901_WriteRegister(dev, 0x74, 0x21);
    PMW3901_WriteRegister(dev, 0x75, 0x1F);
    PMW3901_WriteRegister(dev, 0x4A, 0x78);
    PMW3901_WriteRegister(dev, 0x4B, 0x78);
    PMW3901_WriteRegister(dev, 0x44, 0x08);
    PMW3901_WriteRegister(dev, 0x45, 0x50);
    PMW3901_WriteRegister(dev, 0x64, 0xFF);
    PMW3901_WriteRegister(dev, 0x65, 0x1F);
    PMW3901_WriteRegister(dev, 0x7F, 0x14);
    PMW3901_WriteRegister(dev, 0x65, 0x67);
    PMW3901_WriteRegister(dev, 0x66, 0x08);
    PMW3901_WriteRegister(dev, 0x63, 0x70);
    PMW3901_WriteRegister(dev, 0x7F, 0x15);
    PMW3901_WriteRegister(dev, 0x48, 0x48);
    PMW3901_WriteRegister(dev, 0x7F, 0x07);
    PMW3901_WriteRegister(dev, 0x41, 0x0D);
    PMW3901_WriteRegister(dev, 0x43, 0x14);
    PMW3901_WriteRegister(dev, 0x4B, 0x0E);
    PMW3901_WriteRegister(dev, 0x45, 0x0F);
    PMW3901_WriteRegister(dev, 0x44, 0x42);
    PMW3901_WriteRegister(dev, 0x4C, 0x80);
    PMW3901_WriteRegister(dev, 0x7F, 0x10);
    PMW3901_WriteRegister(dev, 0x5B, 0x02);
    PMW3901_WriteRegister(dev, 0x7F, 0x07);
    PMW3901_WriteRegister(dev, 0x40, 0x41);
    PMW3901_WriteRegister(dev, 0x70, 0x00);

    HAL_Delay(10);

    PMW3901_WriteRegister(dev, 0x32, 0x44);
    PMW3901_WriteRegister(dev, 0x7F, 0x07);
    PMW3901_WriteRegister(dev, 0x40, 0x40);
    PMW3901_WriteRegister(dev, 0x7F, 0x06);
    PMW3901_WriteRegister(dev, 0x62, 0xF0);
    PMW3901_WriteRegister(dev, 0x63, 0x00);
    PMW3901_WriteRegister(dev, 0x7F, 0x0D);
    PMW3901_WriteRegister(dev, 0x48, 0xC0);
    PMW3901_WriteRegister(dev, 0x6F, 0xD5);
    PMW3901_WriteRegister(dev, 0x7F, 0x00);
    PMW3901_WriteRegister(dev, 0x5B, 0xA0);
    PMW3901_WriteRegister(dev, 0x4E, 0xA8);
    PMW3901_WriteRegister(dev, 0x5A, 0x50);
    PMW3901_WriteRegister(dev, 0x40, 0x80);

    HAL_Delay(240);

    PMW3901_WriteRegister(dev, 0x7F, 0x14);
    PMW3901_WriteRegister(dev, 0x6F, 0x1C);
    PMW3901_WriteRegister(dev, 0x7F, 0x00);

#endif

    PMW3901_ClearMotion(dev);
    dev->motion_irq_flag = 0;
    dev->measurements.flow_scale = PMW3901_FLOW_RAD_PER_COUNT;
    dev->measurements.velocity_x_mps = 0.0f;
    dev->measurements.velocity_y_mps = 0.0f;
    dev->measurements.position_x_m = 0.0f;
    dev->measurements.position_y_m = 0.0f;
	dev->measurements.motion_dt = 0.0f;
	dev->data.delta_angle_body_x_rad = 0.0f;
	dev->data.delta_angle_body_y_rad = 0.0f;
	dev->data.delta_angle_body_z_rad = 0.0f;
	dev->data.gyro_integration_dt_s = 0.0f;
	dev->data.q_bw[0] = 1.0f;
	dev->data.q_bw[1] = 0.0f;
	dev->data.q_bw[2] = 0.0f;
	dev->data.q_bw[3] = 0.0f;
	dev->data.velocity_z_world_mps = 0.0f;
	dev->motion_read_counter = 0U;
	dev->motion_rejected_counter = 0U;
	dev->no_motion_counter = 0U;
	dev->bad_surface_counter = 0U;
	dev->outlier_counter = 0U;
	dev->invalid_dt_counter = 0U;
	dev->spi_error_counter = 0U;
    dev->last_motion_read_ms = 0U;
	dev->last_motion_read_cycles = 0U;
    dev->last_valid_motion_ms = 0U;
	dev->spi_transaction_error = 0U;

    return PMW3901_OK;
}



/*********************************************************************
 * @fn      PMW3901_MotionDetected
 *
 * @param   *dev: device struct
 *
 * @brief   Check if device senses motion
 *
 * @return  0 OK, 1 NOK
 */
uint8_t PMW3901_MotionDetected(s_PMW3901 *dev)
{
    if (dev == NULL || dev->pinout.MOT_Port == NULL)
    {
        return 0;
    }

    // MOTION pin is active low
    return (HAL_GPIO_ReadPin(dev->pinout.MOT_Port, dev->pinout.MOT_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
}



/*********************************************************************
 * @fn      PMW3901_ReadMotion
 *
 * @param   *dev: device struct
 *
 * @brief
 *
 * @return  0 OK, 1 NOK
 */
uint8_t PMW3901_ReadMotion(s_PMW3901 *dev)
{
	uint8_t xl, xh, yl, yh;
	uint8_t shutter_l, shutter_h;

	if (dev == NULL)
	{
		return PMW3901_ERR_NULL;
	}

	PMW3901_ReadRegister(dev, PMW3901_REG_MOTION, &dev->raw_data.motion);

	PMW3901_ReadRegister(dev, PMW3901_REG_DELTA_X_L, &xl);
	PMW3901_ReadRegister(dev, PMW3901_REG_DELTA_X_H, &xh);

	PMW3901_ReadRegister(dev, PMW3901_REG_DELTA_Y_L, &yl);
	PMW3901_ReadRegister(dev, PMW3901_REG_DELTA_Y_H, &yh);

	PMW3901_ReadRegister(dev, PMW3901_REG_SQUAL, &dev->raw_data.squal);

	PMW3901_ReadRegister(dev, PMW3901_REG_RAW_DATA_SUM, &dev->raw_data.raw_data_sum);

	PMW3901_ReadRegister(dev, PMW3901_REG_MAX_RAW_DATA, &dev->raw_data.max_raw_data);

	PMW3901_ReadRegister(dev, PMW3901_REG_MIN_RAW_DATA, &dev->raw_data.min_raw_data);

	PMW3901_ReadRegister(dev, PMW3901_REG_SHUTTER_LOWER, &shutter_l);

	PMW3901_ReadRegister(dev, PMW3901_REG_SHUTTER_UPPER, &shutter_h);

	dev->raw_data.delta_x = (int16_t)((uint16_t)xl | ((uint16_t)xh << 8));
	dev->raw_data.delta_y = (int16_t)((uint16_t)yl | ((uint16_t)yh << 8));

	dev->raw_data.shutter = (uint16_t)shutter_l | ((uint16_t)shutter_h << 8);

	return PMW3901_OK;
}



/*********************************************************************
 * @fn      PMW3901_ReadMotionBurst
 *
 * @param   *dev: device struct
 *
 * @brief   Read coherent motion burst frame
 *
 * @return  0 OK, 1 NOK
 */
uint8_t PMW3901_ReadMotionBurst(s_PMW3901 *dev)
{
    uint8_t burst[12];

    if (dev == NULL)
    {
        return PMW3901_ERR_NULL;
    }

    pmw_cs_low(dev);
	dev->spi_transaction_error = 0U;

    pmw_spi_txrx(dev, PMW3901_REG_MOTION_BURST & PMW3901_READ_MASK);

    pmw_delay_us(PMW3901_TSRAD_US);

    for (uint8_t i = 0; i < sizeof(burst); i++)
    {
        burst[i] = pmw_spi_txrx(dev, PMW3901_SPI_DUMMY);
    }

    pmw_cs_high(dev);

    pmw_delay_us(PMW3901_TSRR_US);
	if (dev->spi_transaction_error) return PMW3901_ERR_SPI;

    dev->raw_data.motion = burst[0];

    dev->raw_data.delta_x =(int16_t)((uint16_t)burst[2] | ((uint16_t)burst[3] << 8));

    dev->raw_data.delta_y = (int16_t)((uint16_t)burst[4] | ((uint16_t)burst[5] << 8));

    dev->raw_data.squal = burst[6];
    dev->raw_data.raw_data_sum = burst[7];
    dev->raw_data.max_raw_data = burst[8];
    dev->raw_data.min_raw_data = burst[9];

    dev->raw_data.shutter = ((uint16_t)burst[10] << 8) | (uint16_t)burst[11];

    return PMW3901_OK;
}



/*********************************************************************
 * @fn      PMW3901_MotionValid
 *
 * @param   *dev: device struct
 *
 * @brief   Check if latest motion data is valid
 *
 * @return  1 valid, 0 invalid
 */
uint8_t PMW3901_MotionValid(s_PMW3901 *dev)
{
    if (dev == NULL)
    {
        return 0U;
    }

    // Motion bit
    dev->data.motion_valid = ((dev->raw_data.motion & 0x80U) != 0U) ? 1U : 0U;

    // A surface quality above zero marks a usable PMW frame.
    dev->data.surface_valid = (dev->raw_data.squal > 0U) ? 1U : 0U;

    return (dev->data.motion_valid && dev->data.surface_valid) ? 1U : 0U;
}


/*********************************************************************
 * @fn      PMW3901_ClearMotion
 *
 * @param   *dev: device struct
 *
 * @brief   Clear latest motion data
 *
 * @return  None
 */
void PMW3901_ClearMotion(s_PMW3901 *dev)
{
    if (dev == NULL)
    {
        return;
    }

    dev->raw_data.motion = 0U;

    dev->raw_data.delta_x = 0;
    dev->raw_data.delta_y = 0;

    dev->raw_data.squal = 0U;
    dev->raw_data.raw_data_sum = 0U;
    dev->raw_data.max_raw_data = 0U;
    dev->raw_data.min_raw_data = 0U;

    dev->raw_data.shutter = 0U;

    dev->data.motion_valid = 0U;
    dev->data.surface_valid = 0U;
    dev->data.flow_valid = 0U;
}



/*********************************************************************
 * @fn      PMW3901_ResetMotionEstimate
 *
 * @param   *dev: device struct
 *
 * @brief   Reset the local horizontal origin and motion estimate
 *
 * @return  None
 */
void PMW3901_ResetMotionEstimate(s_PMW3901 *dev)
{
    if (dev == NULL) return;

    pmw_gyro_reset(&dev->gyro_interval);

    PMW3901_ClearMotion(dev);
    dev->data.position_x = 0;
    dev->data.position_y = 0;
    dev->measurements.velocity_x_mps = 0.0f;
    dev->measurements.velocity_y_mps = 0.0f;
    dev->measurements.position_x_m = 0.0f;
    dev->measurements.position_y_m = 0.0f;
    dev->measurements.flow_x = 0.0f;
    dev->measurements.flow_y = 0.0f;
    dev->measurements.flow_x_corrected = 0.0f;
    dev->measurements.flow_y_corrected = 0.0f;
    dev->measurements.motion_dt = 0.0f;
    dev->data.delta_angle_body_x_rad = 0.0f;
    dev->data.delta_angle_body_y_rad = 0.0f;
    dev->data.delta_angle_body_z_rad = 0.0f;
    dev->data.gyro_integration_dt_s = 0.0f;
    dev->data.q_bw[0] = 1.0f;
    dev->data.q_bw[1] = 0.0f;
    dev->data.q_bw[2] = 0.0f;
    dev->data.q_bw[3] = 0.0f;
    dev->data.velocity_z_world_mps = 0.0f;
    dev->last_motion_read_ms = 0U;
    dev->last_motion_read_cycles = 0U;
    dev->last_valid_motion_ms = 0U;
}



/*********************************************************************
 * @fn      PMW3901_AccumulateGyro
 *
 * @param   *dev: device struct
 * @param   omega_body_x/y/z_rad_s: body angular velocity [rad/s]
 * @param   dt_s: gyro sample interval [s]
 *
 * @brief   Integrate body rotation over one PMW measurement interval
 *
 * @return  None
 */
void PMW3901_AccumulateGyro(s_PMW3901 *dev, float omega_body_x_rad_s, float omega_body_y_rad_s, float omega_body_z_rad_s, float dt_s)
{
    if (dev == NULL) return;
    (void)dt_s; // Kept API; PMW integration uses the actual clock
    pmw_gyro_push(&dev->gyro_interval, DWT->CYCCNT, SystemCoreClock, omega_body_x_rad_s, omega_body_y_rad_s, omega_body_z_rad_s);
}



/*********************************************************************
 * @fn      PMW3901_GetSQUAL
 *
 * @param   *dev: device struct
 *
 * @brief   Return current surface quality
 *
 * @return  Measurements in struct
 */
uint8_t PMW3901_GetSQUAL(s_PMW3901 *dev)
{
    if (dev == NULL)
    {
        return 0U;
    }

    return dev->raw_data.squal;
}



/*********************************************************************
 * @fn      PMW3901_GetShutter
 *
 * @param   *dev: device struct
 *
 * @brief   Return current shutter value
 *
 * @return  Measurements in struct
 */
uint16_t PMW3901_GetShutter(s_PMW3901 *dev)
{
    if (dev == NULL)
    {
        return 0U;
    }

    return dev->raw_data.shutter;
}



/*********************************************************************
 * @fn      PMW3901_AccumulatePosition
 *
 * @param   *dev: device struct
 *
 * @brief   Integrate optical flow position
 *
 * @return  None
 */
void PMW3901_AccumulatePosition(s_PMW3901 *dev)
{
    if (dev == NULL)
    {
        return;
    }

    if (PMW3901_MotionValid(dev))
    {
        dev->data.position_x += dev->raw_data.delta_x;
        dev->data.position_y += dev->raw_data.delta_y;

        dev->data.filtered_position_x = dev->data.position_x;
        dev->data.filtered_position_y = dev->data.position_y;

        dev->motion_read_counter++;
    }
    else
    {
        dev->motion_rejected_counter++;
    }
}



/*********************************************************************
 * @fn      PMW3901_Update
 *
 * @param   *dev: device struct
 *
 * @brief   Complete PMW3901 processing cycle
 *
 * @return  None
 */
void PMW3901_Update(s_PMW3901 *dev)
{
    if (dev == NULL)
    {
        return;
    }

    dev->data.flow_valid = 0U;

    // Read sensor frame
    if (PMW3901_ReadMotionBurst(dev) != PMW3901_OK)
    {
		dev->data.motion_valid = 0U;
		dev->data.surface_valid = 0U;
		dev->motion_rejected_counter++;
		pmw_gyro_reset(&dev->gyro_interval);
        return;
    }

    uint32_t now_ms = HAL_GetTick();
	uint32_t now_cycles = DWT->CYCCNT;
    float motion_dt = PMW3901_DT;

	// Delta is measured over the interval since the previous burst read
	if (dev->last_motion_read_cycles != 0U)
    {
		uint32_t elapsed_cycles = (uint32_t)(now_cycles - dev->last_motion_read_cycles);
		motion_dt = (float)elapsed_cycles / (float)SystemCoreClock;
    }
	dev->measurements.motion_dt = motion_dt;
    dev->last_motion_read_ms = now_ms;
	dev->last_motion_read_cycles = now_cycles;

	float gyro_angle[3];
	float gyro_dt;
	const uint8_t gyro_interval_ok = pmw_gyro_finish(&dev->gyro_interval, now_cycles, SystemCoreClock, gyro_angle, &gyro_dt);
	const float delta_angle_body_x = gyro_angle[0];
	const float delta_angle_body_y = gyro_angle[1];

	// First burst establishes the shared flow/gyro interval boundary
	if (!gyro_interval_ok)
	{
		dev->invalid_dt_counter++;
		dev->motion_rejected_counter++;
		return;
	}

    // Decode frame validity. No motion is a valid zero-flow sample on a visible surface
    (void)PMW3901_MotionValid(dev);
    if (!dev->data.surface_valid)
    {
		dev->bad_surface_counter++;
        if (dev->last_valid_motion_ms != 0U &&
            (uint32_t)(now_ms - dev->last_valid_motion_ms) >= PMW3901_VELOCITY_TIMEOUT_MS)
        {
            dev->measurements.velocity_x_mps = 0.0f;
            dev->measurements.velocity_y_mps = 0.0f;
            dev->last_valid_motion_ms = 0U;
        }

        dev->motion_rejected_counter++;
        return;
    }

    if (!dev->data.motion_valid)
    {
		dev->no_motion_counter++;
		dev->raw_data.delta_x = 0;
		dev->raw_data.delta_y = 0;
    }

	// Reject impossible pixel jumps instead of integrating them into velocity and position
	if (dev->raw_data.delta_x >= PMW3901_MAX_DELTA_COUNT || dev->raw_data.delta_x <= -PMW3901_MAX_DELTA_COUNT || dev->raw_data.delta_y >= PMW3901_MAX_DELTA_COUNT || dev->raw_data.delta_y <= -PMW3901_MAX_DELTA_COUNT)
	{
		dev->data.motion_valid = 0U;
		dev->outlier_counter++;
		dev->motion_rejected_counter++;
		return;
	}

	// A long scheduling gap does not represent the configured sample period, so reject it instead of clipping dt
	if (!isfinite(motion_dt) || motion_dt <= 0.0f || motion_dt > PMW3901_MAX_VALID_DT_S)
	{
		dev->data.motion_valid = 0U;
		dev->invalid_dt_counter++;
		dev->motion_rejected_counter++;
		return;
	}

    /* Flow calculation based on height */
    // Same as PX4: convert the sensor counts into integrated sensor angles [rad]
    const float sensor_flow_x_rad = (float)dev->raw_data.delta_x * PMW3901_FLOW_RAD_PER_COUNT;
    const float sensor_flow_y_rad = (float)dev->raw_data.delta_y * PMW3901_FLOW_RAD_PER_COUNT;

    // Sensor -> body mounting: sensor X+ = body X+, sensor Y+ = body Y-
    dev->measurements.flow_x = sensor_flow_x_rad;
    dev->measurements.flow_y = -sensor_flow_y_rad;

    float flow_rate = hypotf(dev->measurements.flow_x, dev->measurements.flow_y) / motion_dt;
    if (!isfinite(flow_rate) || flow_rate > PMW3901_MAX_FLOW_RATE_RAD_S)
    {
		dev->data.motion_valid = 0U;
		dev->outlier_counter++;
		dev->motion_rejected_counter++;
		return;
    }

    // Gyro integration must cover the same interval as the PMW motion burst
    if (!isfinite(gyro_dt) || gyro_dt < PMW3901_GYRO_DT_RATIO_MIN * motion_dt || gyro_dt > PMW3901_GYRO_DT_RATIO_MAX * motion_dt)
    {
		dev->invalid_dt_counter++;
		dev->motion_rejected_counter++;
		return;
    }

    // Remove rotational optical flow around the same body axis
    dev->measurements.flow_x_corrected = dev->measurements.flow_x + PMW3901_ROT_COMP_BODY_X_GAIN * delta_angle_body_x;
    dev->measurements.flow_y_corrected = dev->measurements.flow_y - PMW3901_ROT_COMP_BODY_Y_GAIN * delta_angle_body_y;

    // Optical angular flow -> camera translation in body coordinates
    const float range_m = dev->data.altitude_m;
    const float velocity_body_x = -range_m * dev->measurements.flow_y_corrected / motion_dt;
    //const float velocity_body_y = -range_m * dev->measurements.flow_x_corrected / motion_dt;
    const float velocity_body_y = range_m * dev->measurements.flow_x_corrected / motion_dt; // TODO

    // Quaternion body -> world
    const float qw = dev->data.q_bw[0];
    const float qx = dev->data.q_bw[1];
    const float qy = dev->data.q_bw[2];
    const float qz = dev->data.q_bw[3];

    const float R00 = 1.0f - 2.0f * (qy*qy + qz*qz);
    const float R01 = 2.0f * (qx*qy - qw*qz);
    const float R02 = 2.0f * (qx*qz + qw*qy);
    const float R10 = 2.0f * (qx*qy + qw*qz);
    const float R11 = 1.0f - 2.0f * (qx*qx + qz*qz);
    const float R12 = 2.0f * (qy*qz - qw*qx);
    const float R20 = 2.0f * (qx*qz - qw*qy);
    const float R21 = 2.0f * (qy*qz + qw*qx);
    const float R22 = 1.0f - 2.0f * (qx*qx + qy*qy);

    if (!isfinite(R22) || fabsf(R22) < 0.2f)
    {
		dev->motion_rejected_counter++;
		return;
    }

    // Remove horizontal velocity caused by tilt during vertical world motion
    const float velocity_body_z = (dev->data.velocity_z_world_mps - R20 * velocity_body_x - R21 * velocity_body_y) / R22;

    // Full body -> world rotation
    const float velocity_world_x = R00 * velocity_body_x + R01 * velocity_body_y + R02 * velocity_body_z;
    const float velocity_world_y = R10 * velocity_body_x + R11 * velocity_body_y + R12 * velocity_body_z;
    const float velocity_alpha = 1.0f - expf(-motion_dt / PMW3901_VELOCITY_LPF_TAU_S);

    dev->measurements.velocity_x_mps += velocity_alpha * (velocity_world_x - dev->measurements.velocity_x_mps);
    dev->measurements.velocity_y_mps += velocity_alpha * (velocity_world_y - dev->measurements.velocity_y_mps);

    // Position uses unfiltered velocity; LPF is only for velocity sent to the controller
    dev->measurements.position_x_m += velocity_world_x * motion_dt;
    dev->measurements.position_y_m += velocity_world_y * motion_dt;

    dev->last_valid_motion_ms = now_ms;
    dev->motion_read_counter++;
    dev->data.flow_valid = 1U;
}
