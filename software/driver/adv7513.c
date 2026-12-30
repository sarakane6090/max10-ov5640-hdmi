/* SPDX-License-Identifier: MIT */
#include "adv7513.h"
#include "../board.h"
#include "../utils/log.h"
#include "altera_avalon_i2c.h"

static ALT_AVALON_I2C_DEV_t *i2c_dev;

int adv7513_write(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = {reg, val};
    return alt_avalon_i2c_master_tx(i2c_dev, tx, 2,
                                    ALT_AVALON_I2C_NO_INTERRUPTS) == 0;
}
int adv7513_read(uint8_t reg, uint8_t *val)
{
    uint8_t tx[1] = {reg};
    return alt_avalon_i2c_master_tx_rx(i2c_dev, tx, 1, val, 1,
                                       ALT_AVALON_I2C_NO_INTERRUPTS) == 0;
}


int adv7513_open(const char *name)
{
    i2c_dev = alt_avalon_i2c_open(name);
    if (!i2c_dev) return 0;
    alt_avalon_i2c_master_target_set(i2c_dev, 0x72 >> 1);
    return 1;
}
