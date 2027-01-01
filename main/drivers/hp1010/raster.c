// GPL-2.0-or-later. HP LaserJet 1010 FastRaster (LJFastRaster) driver.
// URF/PWG raster decoding & 4x4 ordered dither based on drivers/hp1020/raster.c;
// FastRaster PCL XL encapsulation + DeltaPlus compression from HPLIP and
// hp-laserjet-1010-macos-driver (verified byte-identical to HPLIP, 720 cases).
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdio.h>
#include "deltaplus.h"
#include "print_options.h"
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#define LARGE(n) heap_caps_malloc(n, MALLOC_CAP_SPIRAM)
#else
#define LARGE(n) malloc(n)
#endif
#define CAP (5600*1024)
#define OUT_DPI 600
typedef uint8_t U;

/* 4x4 Bayer (default) and 8x8 clustered-dot screen thresholds (from the
   distance-sorted 45-degree screen used by the HP1010 FastRaster driver). */
static const U bayer4[16]={0,8,2,10,12,4,14,6,3,11,1,9,15,7,13,5};
static const U cluster8[64]={
     97, 41, 49,105,217,177,169,209,
     33,  1,  9, 57,153,249,241,129,
     89, 25, 17, 65,161,233,225,185,
    121, 81, 73,113,201,137,145,193,
    197,181,173,213,101, 45, 53,109,
    157,229,245,133, 37,  5, 13, 61,
    165,237,253,189, 93, 29, 21, 69,
    205,141,149,221,125, 85, 77,117
};

/* PCL XL command sequences (from HPLIP PrinterCommands.h). */
static const U BeginSession[] = {
    0xC0,0x00,0xF8,0x86, 0xC0,0x03,0xF8,0x8F,
    0xD1,0x58,0x02,0x58,0x02,0xF8,0x89, 0x41
};
static const U VUExtn3[] = { 0xC2,0x11,0x20,0x70,0x68,0xF8,0x91,0x46 };
static const U OpenDataSource[] = { 0xC0,0x00,0xF8,0x88,0xC0,0x01,0xF8,0x82,0x48 };
static const U BeginPage[] = {
    0x43, 0xD3,0x00,0x00,0x00,0x00,0xF8,0x2A,0x75,
    0xC0,0x07,0xF8,0x03,0x6A, 0xC0,0xCC,0xF8,0x2C,0x7B,
    0xD3,0x00,0x00,0x00,0x00,0xF8,0x4C,0x6B
};
static const U EnterFRMode[] = { 0xC2,0x06,0x20,0x70,0x68,0xF8,0x91,0xC2 };
static const U EndPage[] = { 0x44 };
static const U CloseDataSource[] = { 0x49 };
static const U EndSession[] = { 0x42 };

typedef struct {
    U *buf;                 /* CAP output buffer, ownership passed to emit */
    int pos;
    U *band;                /* FR_BAND_HEIGHT * stride 1bpp */
    U *comp;                /* 2 * FR_BAND_HEIGHT * stride compression scratch */
    U lines[2][880],cache[4][880],in[2481*3+6],head[1796];
    int band_row,y,width,height,stride;
    bool failed;
} Page;

static void out(Page *p,const void *d,int n){
    if(p->failed||p->pos+n>CAP){p->failed=true;return;}
    memcpy(p->buf+p->pos,d,n);p->pos+=n;
}
static void send_band(Page *p,int rows,int y_offset){
    if(p->failed)return;
    uint32_t cap=2*FR_BAND_HEIGHT*p->stride;
    uint32_t size=cap;
    uint16_t comp=FR_COMP_DELTAPLUS;
    const U *data=p->comp;
    if(!dp_compress(p->comp,&size,p->band,p->stride,rows,FR_HT_DIST)){
        comp=FR_COMP_RAW;data=p->band;size=(uint32_t)rows*p->stride;
    }
    out(p,EnterFRMode,sizeof EnterFRMode);
    uint8_t len[7];
    uint32_t total=size+25;
    len[0]=total;len[1]=total>>8;len[2]=total>>16;len[3]=total>>24; /* VUDataLength LE */
    len[4]=0xF8;len[5]=0x92;len[6]=0x46;
    out(p,len,sizeof len);
    uint8_t hdr[25]={0};
    hdr[1]=1;hdr[2]=OUT_DPI>>8;hdr[3]=OUT_DPI&0xFF;
    hdr[4]=comp>>8;hdr[5]=comp&0xFF;
    hdr[6]=3;
    hdr[12]=size>>24;hdr[13]=size>>16;hdr[14]=size>>8;hdr[15]=size;
    hdr[16]=((p->stride*8)>>8)&0xFF;hdr[17]=(p->stride*8)&0xFF;
    hdr[18]=rows>>8;hdr[19]=rows&0xFF;
    hdr[22]=y_offset>>8;hdr[23]=y_offset&0xFF;
    hdr[24]=1;
    out(p,hdr,sizeof hdr);
    out(p,data,size);
}
static void line(Page *p){
    memcpy(p->band+(size_t)p->band_row*p->stride,p->lines[p->y&1],p->stride);
    if(++p->band_row==FR_BAND_HEIGHT){
        send_band(p,FR_BAND_HEIGHT,p->y+1-FR_BAND_HEIGHT);
        p->band_row=0;
    }
    p->y++;
#ifdef ESP_PLATFORM
    if(!(p->y%32))vTaskDelay(1);
#endif
}
static uint32_t get(const U *b){return (uint32_t)b[0]<<24|b[1]<<16|b[2]<<8|b[3];}
#define UEL "\033%-12345X"
static void start_job(Page *p){
    const PrintOpts *o=print_opts_active();
    char intro[384];
    int n=snprintf(intro,sizeof intro,
        "\033E\033%%-12345X@PJL JOB\n@PJL SET RESOLUTION=600\n@PJL SET BITSPERPIXEL=1\n"
        "@PJL SET TIMEOUT=900\n@PJL SET PAGEPROTECT=AUTO\n@PJL SET DENSITY=%u\n"
        "@PJL SET REPRINT=OFF\n",(unsigned)o->density);
    static const char *ret_names[]={"OFF","LIGHT","MEDIUM","DARK"};
    int ret=o->ret;
    /* HP/macOS drivers switch REt off when EconoMode is enabled. */
    if(ret<0&&o->econo)ret=0;
    if(ret>=0)n+=snprintf(intro+n,sizeof intro-n,"@PJL SET RET=%s\n",ret_names[ret]);
    if(o->econo)n+=snprintf(intro+n,sizeof intro-n,"@PJL SET ECONOMODE=ON\n");
    n+=snprintf(intro+n,sizeof intro-n,"@PJL ENTER LANGUAGE=PCLXL\n) HP-PCL XL;2;0;Comment\n");
    if(n>0&&n<(int)sizeof intro)out(p,intro,n);
    out(p,BeginSession,sizeof BeginSession);
    out(p,VUExtn3,sizeof VUExtn3);
    out(p,OpenDataSource,sizeof OpenDataSource);
}
static inline int pixel_black(int g,int x,int y,const PrintOpts *o){
    if(o->contrast||o->brightness){
        int c=100+o->contrast;
        g=(g-128)*c/100+128+(o->brightness*4)/5;
        if(g<0)g=0;else if(g>255)g=255;
    }
    if(o->halftone==1)return g>cluster8[(y&7)*8+(x&7)];
    if(o->halftone==2)return g>=128;
    return g<8+16*bayer4[(y&3)*4+(x&3)];
}
static void start_page(Page *p,int orientation){
    const U orient[]={0xC0,(U)orientation,0xF8,0x28}; /* 0=portrait, 1=landscape */
    const U media[]={0xC0,0x02,0xF8,0x25}; /* A4 */
    p->band_row=0;p->y=0;
    out(p,orient,sizeof orient);
    out(p,media,sizeof media);
    out(p,BeginPage,sizeof BeginPage);
}
static void finish_job(Page *p){
    static const char end[]=UEL "@PJL EOJ\n" UEL;
    out(p,CloseDataSource,sizeof CloseDataSource);
    out(p,EndSession,sizeof EndSession);
    out(p,end,sizeof end-1);
}
typedef int (*Reader)(void*,U*,int);
static bool page(Page *p,void *ctx,Reader read,bool apple){
    U *h=p->head;
    unsigned w=get(h+(apple?12:372)),r=get(h+(apple?16:376)),dpi=get(h+(apple?20:276));
    unsigned bits=apple?h[0]:get(h+388),cs=apple?h[1]:get(h+400);
    bool ink=!apple&&cs==3;
    bool portrait=w>=2479&&w<=2482&&r>=3506&&r<=3509;
    bool landscape=w>=3507&&w<=3510&&r>=2479&&r<=2482;
    if(dpi!=300||(!portrait&&!landscape))return false;
    if(!apple&&(get(h+280)!=dpi||get(h+396)||get(h+392)!=(w*bits+7)/8||get(h+384)!=(bits==1?1:8)))return false;
    if(bits==24){if(cs!=1&&(apple||cs!=19))return false;}
    else if((bits!=8&&bits!=1)||(cs!=0&&cs!=4&&!ink&&(apple||cs!=18)))return false;
    int unit=(bits+7)/8,bytes=(w*bits+7)/8;
    p->width=landscape?7016:4960;
    p->height=landscape?4960:7016;
    p->stride=landscape?880:624;
    int eff=p->width/8;
    start_page(p,landscape?1:0);
    const PrintOpts *opts=print_opts_active();
    for(unsigned y=0;y<r;){
        U rep;
        if(read(ctx,&rep,1)!=1||y+rep>=r)return false;
        for(int j=0;j<bytes;){
            U c;if(read(ctx,&c,1)!=1)return false;
            if(c==128){memset(p->in+j,ink?0:255,bytes-j);break;}
            int n=(c>128?257-c:c+1)*unit;
            if(j+n>bytes||read(ctx,p->in+j,c>128?n:unit)!=1)return false;
            if(c<128&&unit==1)memset(p->in+j,p->in[j],n);
            else if(c<128)for(int k=unit;k<n;k+=unit)memcpy(p->in+j+k,p->in+j,unit);
            j+=n;
        }
        unsigned cached=0;
        y+=rep+1;
        while(p->y<(int)y*2&&p->y<p->height&&!p->failed){
            int phase=p->y&3;
            U *out_row=p->lines[p->y&1],*row=p->cache[phase];
            if(!(cached&(1u<<phase))){
                memset(row,0,p->stride);
                int t0=8+16*bayer4[phase*4],t1=8+16*bayer4[phase*4+1];
                int t2=8+16*bayer4[phase*4+2],t3=8+16*bayer4[phase*4+3];
                if(bits==8){
                    if(w<2480)p->in[w]=ink?0:255;
                    if(!opts->contrast&&!opts->brightness&&!opts->halftone){
                        for(int i=0;i<eff;i++){
                            U *v=p->in+4*i;
                            int a=v[0],b=v[1],c=v[2],e=v[3];
                            if(ink){a=255-a;b=255-b;c=255-c;e=255-e;}
                            row[i]=((a<t0)<<7)|((a<t1)<<6)|((b<t2)<<5)|((b<t3)<<4)|
                                   ((c<t0)<<3)|((c<t1)<<2)|((e<t2)<<1)|(e<t3);
                        }
                    }else{
                        for(unsigned x=0;x<w;x++){
                            int g=p->in[x];
                            if(ink)g=255-g;
                            if(pixel_black(g,(int)x,p->y,opts))row[x/4]|=128>>(x&3);
                        }
                    }
                }else{
                    for(unsigned x=0;x<w;x++){
                        U *v=p->in+(bits==1?x/8:x*unit);
                        int g=bits==1?((*v&(128>>(x%8)))?255:0):(77*v[0]+150*v[1]+29*v[2])>>8;
                        if(ink)g=255-g;
                        int pair=x&1?2*(g<t2)+(g<t3):2*(g<t0)+(g<t1);
                        row[x/4]|=pair<<(6-2*(x&3));
                    }
                }
                cached|=1u<<phase;
            }
            memcpy(out_row,row,p->stride);
            line(p);
        }
    }
    while(p->y<p->height&&!p->failed){memset(p->lines[p->y&1],0,p->stride);line(p);}
    /* HPLIP/macOS always emit full 128-row bands; pad the tail with white. */
    if(p->band_row>0){
        memset(p->band+(size_t)p->band_row*p->stride,0,
               (size_t)(FR_BAND_HEIGHT-p->band_row)*p->stride);
        send_band(p,FR_BAND_HEIGHT,p->y-p->band_row);
    }
    if(!p->failed)out(p,EndPage,sizeof EndPage);
    return !p->failed;
}
// emit takes ownership, including on USB failure
int raster_hp1010(void *ctx,Reader read,bool (*emit)(U*,size_t)){
    U sig[12];if(read(ctx,sig,4)!=1)return -1;
    bool apple=!memcmp(sig,"UNIR",4);unsigned count=0;
    if(apple){
        if(read(ctx,sig+4,8)!=1||memcmp(sig,"UNIRAST\0",8))return -1;
        count=get(sig+8);
    }else if(memcmp(sig,"RaS2",4))return -1;
    U *buf=LARGE(CAP);if(!buf)return -2;
    int pages=0;
    Page *p=calloc(1,sizeof(Page));if(!p){free(buf);return -2;}
    p->buf=buf;p->pos=0;p->band=LARGE(FR_BAND_HEIGHT*880);
    p->comp=LARGE(2*FR_BAND_HEIGHT*880);
    if(!p->band||!p->comp){free(p->band);free(p->comp);free(p);free(buf);return -2;}
    start_job(p);
    for(int i=0;;i++){
        int rc=read(ctx,p->head,apple?32:1796);
        if(rc!=1||i>=100||(count&&(unsigned)i>=count))break;
        if(!page(p,ctx,read,apple)){pages=-1;break;}
        pages++;
    }
    if(pages>0)finish_job(p);
    int n=p->pos;
    free(p->band);free(p->comp);free(p);
    if(pages<=0||n<=0){free(buf);return -1;}
    if(!emit(buf,n))return -2;
    return pages;
}
