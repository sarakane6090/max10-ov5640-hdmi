#include <stdio.h>
#include <stdint.h>
#include "system.h"
#include "io.h"

int main(void)
{
    uint32_t count = 0;
    printf("Hello from Nios V/m on MAX 10!\n");
    fflush(stdout);
    while (1) {
        /* LEDs are active-low: invert the counter bits */
        IOWR_32DIRECT(LED_PIO_BASE, 0, (~count) & 0x1F);
        printf("count = %lu\n", (unsigned long)count);
        fflush(stdout);
        count++;
        for (volatile uint32_t i = 0; i < 2500000; i++) {
            /* busy wait ~0.5 s at 50 MHz (rough) */
        }
    }
    return 0;
}
