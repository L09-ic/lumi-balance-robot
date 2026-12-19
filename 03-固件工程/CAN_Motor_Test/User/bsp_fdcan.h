#ifndef __BSP_FDCAN_H__
#define __BSP_FDCAN_H__

#include "main.h"
#include "fdcan.h"

#define hcan_t FDCAN_HandleTypeDef

/* Classic CAN, standard 11-bit IDs, 1 Mbps. */
void bsp_can_init(void);

/* Send one classic standard-ID frame.  0 = queued, 1 = Tx FIFO full, 2 = error. */
uint8_t can_send(hcan_t *hcan, uint16_t id, const uint8_t *data, uint8_t len);

/* Read one frame from Rx FIFO0.  0 = OK, 1 = empty, 2 = error. */
uint8_t can_read(hcan_t *hcan, uint16_t *id, uint8_t *data, uint8_t *len);

/* Bus health, used only for the report. */
void can_get_bus_status(hcan_t *hcan,
                        uint8_t *lec,
                        uint8_t *bus_off,
                        uint8_t *err_passive,
                        uint16_t *tx_err,
                        uint16_t *rx_err);

#endif /* __BSP_FDCAN_H__ */
