// GPL-2.0-or-later. Dispatch raster encoding by the currently attached printer.
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "identity.h"
typedef uint8_t U;
extern int raster_hp1020(void*,int(*)(void*,U*,int),bool(*)(U*,size_t));
extern int raster_hp1010(void*,int(*)(void*,U*,int),bool(*)(U*,size_t));
int raster(void *ctx,int (*read)(void*,U*,int),bool (*emit)(U*,size_t)){
    usb_report_t r;get_report(&r);
    if(driver_for(r.vendor,r.product)==DRIVER_HP1010)
        return raster_hp1010(ctx,read,emit);
    return raster_hp1020(ctx,read,emit);
}
