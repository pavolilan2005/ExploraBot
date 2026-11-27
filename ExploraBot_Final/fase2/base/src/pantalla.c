/** @file pantalla.c
 * @brief Presentacion local de telemetria EB1.
 * @version 1.0.3
 * Pines, orientacion y fuente de la PCB original de pavolilan2005/EstacionTerrena.
 */
#include <ctype.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "pantalla.h"

typedef struct { char line[251], version[16]; TickType_t rx; aviso_t aviso; } vista_t;
static QueueHandle_t vistas;
static SemaphoreHandle_t done;
static esp_lcd_panel_handle_t panel;
static DMA_ATTR uint16_t pixels[16][240];

static bool transfer_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *event, void *ctx) {
    BaseType_t wake=pdFALSE;
    xSemaphoreGiveFromISR(done,&wake);
    return wake==pdTRUE;
}
static const uint8_t *glyph_for(char input)
{
    static const uint8_t font[][5] = {
        {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36},
        {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C},
        {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
        {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F},
        {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01},
        {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
        {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F},
        {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
        {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
        {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01},
        {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F},
        {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
        {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43},
        {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
        {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
        {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
        {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
        {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E},
    };
    static const uint8_t blank[5] = {0,0,0,0,0};
    static const uint8_t equal[5] = {0x14,0x14,0x14,0x14,0x14};
    static const uint8_t dot[5] = {0x00,0x60,0x60,0x00,0x00};
    static const uint8_t comma[5] = {0x00,0x40,0x20,0x00,0x00};
    static const uint8_t semicolon[5] = {0x00,0x56,0x36,0x00,0x00};
    static const uint8_t colon[5] = {0x00,0x36,0x36,0x00,0x00};
    static const uint8_t dash[5] = {0x08,0x08,0x08,0x08,0x08};
    static const uint8_t slash[5] = {0x20,0x10,0x08,0x04,0x02};
    static const uint8_t percent[5] = {0x63,0x13,0x08,0x64,0x63};
    static const uint8_t question[5] = {0x02,0x01,0x51,0x09,0x06};

    char c = (char)toupper((unsigned char)input);
    if (c >= 'A' && c <= 'Z') return font[c - 'A'];
    if (c >= '0' && c <= '9') return font[26 + c - '0'];
    switch (c) {
        case ' ': return blank;
        case '=': return equal;
        case '.': return dot;
        case ',': return comma;
        case ';': return semicolon;
        case ':': return colon;
        case '-': return dash;
        case '/': return slash;
        case '%': return percent;
        default: return question;
    }
}

// Colores RGB565 en orden de bytes del bus SPI.
#define COLOR(c) ((uint16_t)(((c)>>8)|((c)<<8)))
enum {
    FONDO=COLOR(0x08a3)  /* #08151e */,
    TARJETA=COLOR(0x1126)  /* #102632 */,
    BLANCO=COLOR(0xe7bf)  /* #e4f6fa */,
    CIAN=COLOR(0x475d)  /* #41e8ef */,
    AZUL=COLOR(0x7e7d)  /* #79cced */,
    ROJO=COLOR(0xfb8b)  /* #ff705e */,
    GRIS=COLOR(0xa619)  /* #a6c2cc */
};

static void fondo(uint16_t color) {
    for (unsigned y=0;y<16;y++)
        for (unsigned x=0;x<240;x++) pixels[y][x]=color;
}

static void texto(int x, const char *s, int escala, uint16_t color) {
    int y=(16-7*escala)/2;
    for (;*s && x+5*escala<=240;s++,x+=6*escala) {
        const uint8_t *g=glyph_for(*s=='_'?' ':*s);
        for (int col=0;col<5*escala;col++)
            for (int fila=0;fila<7*escala;fila++)
                if (g[col/escala] & (1u<<(fila/escala))) pixels[y+fila][x+col]=color;
    }
}

static void franja(int y) {
    ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel,0,y,240,y+16,pixels));
    xSemaphoreTake(done,portMAX_DELAY);
}

static void linea(int y, uint16_t bg, int x, const char *s, int escala, uint16_t color) {
    fondo(bg);
    texto(x,s,escala,color);
    franja(y);
}

static const char *valor(const char *s) {
    return s && strcmp(s,"nan") ? s : "--";
}

static void draw(vista_t *v, bool fresh) {
    char *save=NULL;
    const char *f[20]={0};
    if (fresh) {
        char *field=strtok_r(v->line,",",&save);
        for (int i=0;i<20;i++) {
            if (!field && i>=17) break;
            if (!field) {memset(f,0,sizeof f);fresh=false;break;}
            f[i]=field;
            field=strtok_r(NULL,",",&save);
        }
    }
    const char *salud=fresh && f[19] && strlen(f[19])==8?f[19]:"NNNNNNNN";
    const char *sensores[]={"MPU","QMC","HC-SR","TOF-I","TOF-D","BME","ENC-I","ENC-D"};
    for(int fila=0;fila<2;fila++) {
        fondo(TARJETA);
        for(int col=0;col<4;col++) {
            int i=fila*4+col;
            uint16_t color=salud[i]=='G'?COLOR(0x670d):salud[i]=='A'?COLOR(0xfe07):
                           salud[i]=='R'?ROJO:GRIS;
            texto(8+60*col,sensores[i],1,color);
        }
        franja(288+16*fila);
    }
    char versiones[48];
    snprintf(versiones,sizeof versiones,"BASE %s   ROBOT %s",BASE_VERSION,
             fresh && v->version[0]?v->version:"--");
    linea(16,FONDO,10,versiones,1,BLANCO);
    uint16_t acento=!fresh || v->aviso==AVISO_LIMITE ? AZUL :
                    v->aviso==AVISO_ALERTA ? ROJO : CIAN;
    linea(32,TARJETA,10,fresh?"ENLACE ACTIVO":"BUSCANDO ROBOT",1,fresh?CIAN:AZUL);
    linea(64,TARJETA,10,fresh?f[9]:"SIN ENLACE",2,acento);
    linea(80,TARJETA,10,fresh?f[10]:"ESPERANDO TELEMETRIA",1,BLANCO);
    const int indices[]={7,6,8};
    fondo(TARJETA);
    for (int i=0;i<3;i++) {
        const char *s=valor(f[indices[i]]);
        texto(8+80*i,!strcmp(s,"-1")?"--":s,2,BLANCO);
    }
    franja(160);
    fondo(FONDO);
    for (int i=0;i<3;i++) {
        int mm=f[indices[i]]?atoi(f[indices[i]]):0;
        for (int tramo=0;tramo<10;tramo++) {
            uint16_t c=mm>tramo*100 ? (mm<=60?ROJO:CIAN) : TARJETA;
            for (int y=4;y<9;y++) for(int x=0;x<5;x++) pixels[y][8+80*i+7*tramo+x]=c;
        }
    }
    franja(176);
    linea(208,TARJETA,10,valor(f[5]),2,BLANCO);
    fondo(TARJETA);
    texto(10,valor(f[3]),1,BLANCO);
    texto(125,valor(f[4]),1,BLANCO);
    franja(272);
    // Escala de rumbo: oeste a la izquierda, este a la derecha, norte al centro.
    fondo(FONDO);
    if (f[5] && strcmp(f[5],"nan")) {
        int marca=120-(int)(atof(f[5])*110/180);
        if (marca>=0 && marca<240)
            for (int y=1;y<14;y++) pixels[y][marca]=CIAN;
    }
    for(int x=10;x<=230;x+=11)
        for(int y=9;y<(x%55==10?15:12);y++) pixels[y][x]=GRIS;
    franja(224);
}

static void display_task(void *arg) {
    spi_bus_config_t bus={.sclk_io_num=18,.mosi_io_num=23,.miso_io_num=19,
        .quadwp_io_num=-1,.quadhd_io_num=-1,.max_transfer_sz=sizeof pixels};
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST,&bus,SPI_DMA_CH_AUTO));
    esp_lcd_panel_io_handle_t io;
    esp_lcd_panel_io_spi_config_t cfg={.dc_gpio_num=2,.cs_gpio_num=15,.pclk_hz=20000000,
        .lcd_cmd_bits=8,.lcd_param_bits=8,.spi_mode=0,.trans_queue_depth=1,.on_color_trans_done=transfer_done};
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST,&cfg,&io));
    esp_lcd_panel_dev_config_t pcfg={.reset_gpio_num=4,.rgb_ele_order=LCD_RGB_ELEMENT_ORDER_BGR,
        .data_endian=LCD_RGB_DATA_ENDIAN_BIG,.bits_per_pixel=16};
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io,&pcfg,&panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel,true,false));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel,true));
    for (int y=0;y<320;y+=16) linea(y,FONDO,0,"",1,BLANCO);
    linea(0,FONDO,10,"EXPLORABOT",2,CIAN);
    linea(48,TARJETA,10,"ESTADO",1,GRIS);
    linea(112,FONDO,10,"DISTANCIAS / MM",1,CIAN);
    fondo(TARJETA);
    texto(8,"IZQUIERDA",1,GRIS);
    texto(88,"FRENTE",1,GRIS);
    texto(168,"DERECHA",1,GRIS);
    franja(144);
    linea(192,TARJETA,10,"RUMBO MAGNETICO / GRADOS",1,CIAN);
    linea(240,FONDO,10,"POSICION / MM",1,CIAN);
    fondo(TARJETA);
    texto(10,"X / NORTE",1,GRIS);
    texto(125,"Y / OESTE",1,GRIS);
    franja(256);
    gpio_set_level(27,1);
    while (true) {
        vista_t v;
        bool fresh=xQueuePeek(vistas,&v,0)==pdTRUE && xTaskGetTickCount()-v.rx<pdMS_TO_TICKS(1000);
        draw(&v,fresh);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

void pantalla_iniciar(void) {
    done=xSemaphoreCreateBinary();
    vistas=xQueueCreate(1,sizeof(vista_t));
    configASSERT(done && vistas);
    BaseType_t started=xTaskCreate(display_task,"pantalla",4096,NULL,1,NULL);
    ESP_ERROR_CHECK(started==pdPASS?ESP_OK:ESP_ERR_NO_MEM);
}

void pantalla_actualizar(const char *linea, aviso_t aviso, const char *version) {
    vista_t v={.rx=xTaskGetTickCount(),.aviso=aviso};
    strlcpy(v.version,version,sizeof v.version);
    strlcpy(v.line,linea,sizeof v.line);
    xQueueOverwrite(vistas,&v);
}
