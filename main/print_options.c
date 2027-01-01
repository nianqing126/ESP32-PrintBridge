// GPL-2.0-or-later. Persistent global print options for HP LaserJet 1010.
#include "print_options.h"
#include <string.h>
#ifdef ESP_PLATFORM
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
static SemaphoreHandle_t opts_lock;
#endif

static PrintOpts current = {3, 0, -1, 0, 0, 0}; // density=3, econo=off, RET unset, neutral curve, 4x4 Bayer
static PrintOpts job_override;
static bool override_valid;

static bool valid(const PrintOpts *o){
    if(!o)return false;
    if(o->density<1||o->density>5)return false;
    if(o->econo>1)return false;
    if(o->ret<-1||o->ret>3)return false;
    if(o->contrast<-100||o->contrast>100)return false;
    if(o->brightness<-100||o->brightness>100)return false;
    if(o->halftone>2)return false;
    return true;
}

void print_opts_load(void){
#ifdef ESP_PLATFORM
    if(!opts_lock)opts_lock=xSemaphoreCreateMutex();
    nvs_handle_t h;
    if(nvs_open("printbridge",NVS_READONLY,&h)==ESP_OK){
        uint8_t b[8]={0};size_t n=sizeof b;
        if(nvs_get_blob(h,"popts",b,&n)==ESP_OK&&n==sizeof b&&b[0]==0x50&&b[1]==1){
            PrintOpts o;
            o.density=b[2];o.econo=b[3];o.ret=(int8_t)b[4]-1;
            o.contrast=(int8_t)b[5];o.brightness=(int8_t)b[6];o.halftone=b[7];
            if(valid(&o))current=o;
        }
        nvs_close(h);
    }
#endif
}

static void opts_take(void){
#ifdef ESP_PLATFORM
    if(opts_lock)xSemaphoreTake(opts_lock,portMAX_DELAY);
#endif
}
static void opts_give(void){
#ifdef ESP_PLATFORM
    if(opts_lock)xSemaphoreGive(opts_lock);
#endif
}

static bool save(const PrintOpts *o){
    if(!valid(o))return false;
#ifdef ESP_PLATFORM
    uint8_t b[8]={0x50,1,o->density,o->econo,(uint8_t)(o->ret+1),
                  (uint8_t)o->contrast,(uint8_t)o->brightness,o->halftone};
    nvs_handle_t h;
    if(nvs_open("printbridge",NVS_READWRITE,&h)!=ESP_OK)return false;
    esp_err_t e=nvs_set_blob(h,"popts",b,sizeof b);
    if(e==ESP_OK)e=nvs_commit(h);
    nvs_close(h);
    if(e!=ESP_OK)return false;
#endif
    opts_take();
    current=*o;
    opts_give();
    return true;
}

bool print_opts_set(const PrintOpts *o){return save(o);}
void print_opts_reset(void){PrintOpts d={3,0,-1,0,0,0};save(&d);}

const PrintOpts *print_opts_get(void){return &current;}

void print_opts_job_begin(const PrintOpts *o){
    if(o&&valid(o)){job_override=*o;override_valid=true;}
    else override_valid=false;
}
void print_opts_job_end(void){override_valid=false;}
const PrintOpts *print_opts_active(void){return override_valid?&job_override:&current;}
