#include "mt6701_board.h"

#include <stddef.h>
#include <string.h>

#include "main.h"
#include "spi.h"

#define MT6701_BOARD_SPI_TIMEOUT_MS 2U

typedef struct
{
  SPI_HandleTypeDef *spi;
  GPIO_TypeDef *csn_port;
  uint16_t csn_pin;
  uint32_t timeout_ms;
} Mt6701BoardTransport;

typedef struct
{
  Mt6701BoardTransport transport;
  Mt6701 encoder;
} Mt6701BoardChannel;

static Mt6701BoardChannel mt6701_channels[MT6701_BOARD_WHEEL_COUNT] = {
  [MT6701_BOARD_WHEEL_LEFT] = {
    .transport = {
      .spi = &hspi4,
      .csn_port = MT6701_LEFT_CSN_GPIO_Port,
      .csn_pin = MT6701_LEFT_CSN_Pin,
      .timeout_ms = MT6701_BOARD_SPI_TIMEOUT_MS
    }
  },
  [MT6701_BOARD_WHEEL_RIGHT] = {
    .transport = {
      .spi = &hspi1,
      .csn_port = MT6701_RIGHT_CSN_GPIO_Port,
      .csn_pin = MT6701_RIGHT_CSN_Pin,
      .timeout_ms = MT6701_BOARD_SPI_TIMEOUT_MS
    }
  }
};

static bool mt6701_board_initialized = false;

static bool Mt6701Board_ReadFrame(void *context, uint32_t *frame)
{
  static const uint8_t tx_dummy[3] = {0xFFU, 0xFFU, 0xFFU};
  uint8_t rx[3] = {0U, 0U, 0U};
  const Mt6701BoardTransport *transport =
    (const Mt6701BoardTransport *)context;
  HAL_StatusTypeDef status;

  if ((transport == NULL) || (transport->spi == NULL) ||
      (transport->csn_port == NULL) || (frame == NULL) ||
      (__get_IPSR() != 0U))
  {
    return false;
  }

  HAL_GPIO_WritePin(transport->csn_port, transport->csn_pin, GPIO_PIN_RESET);
  status = HAL_SPI_TransmitReceive(transport->spi, tx_dummy, rx,
                                   (uint16_t)sizeof(rx),
                                   transport->timeout_ms);
  HAL_GPIO_WritePin(transport->csn_port, transport->csn_pin, GPIO_PIN_SET);
  if (status != HAL_OK)
  {
    return false;
  }

  *frame = ((uint32_t)rx[0] << 16U) |
           ((uint32_t)rx[1] << 8U) |
           (uint32_t)rx[2];
  return true;
}

static bool Mt6701Board_InitChannel(Mt6701BoardWheel wheel,
                                    bool direction_inverted)
{
  Mt6701Config config = {
    .read_frame = Mt6701Board_ReadFrame,
    .context = &mt6701_channels[wheel].transport,
    .direction_inverted = direction_inverted
  };

  HAL_GPIO_WritePin(mt6701_channels[wheel].transport.csn_port,
                    mt6701_channels[wheel].transport.csn_pin,
                    GPIO_PIN_SET);
  return Mt6701_Init(&mt6701_channels[wheel].encoder, &config);
}

bool Mt6701Board_Init(const Mt6701BoardConfig *config)
{
  if (config == NULL)
  {
    return false;
  }
  if (mt6701_board_initialized)
  {
    return true;
  }

  if (!Mt6701Board_InitChannel(MT6701_BOARD_WHEEL_LEFT,
                               config->left_direction_inverted) ||
      !Mt6701Board_InitChannel(MT6701_BOARD_WHEEL_RIGHT,
                               config->right_direction_inverted))
  {
    return false;
  }

  mt6701_board_initialized = true;
  return true;
}

bool Mt6701Board_Update(uint32_t now_ms, Mt6701BoardSnapshot *snapshot)
{
  Mt6701BoardSnapshot next_snapshot;

  if ((snapshot == NULL) || !mt6701_board_initialized ||
      (__get_IPSR() != 0U))
  {
    return false;
  }

  (void)memset(&next_snapshot, 0, sizeof(next_snapshot));
  next_snapshot.sample_time_ms = now_ms;
  for (uint32_t index = 0U;
       index < (uint32_t)MT6701_BOARD_WHEEL_COUNT;
       ++index)
  {
    (void)Mt6701_Update(&mt6701_channels[index].encoder, now_ms,
                        &next_snapshot.wheel[index]);
    if (next_snapshot.wheel[index].valid)
    {
      next_snapshot.valid_mask |= 1UL << index;
    }
  }

  *snapshot = next_snapshot;
  return true;
}
