/** @file base.c
 * @brief Estacion terrena V1. Puente ESP-NOW/USB y senales de enlace.
 * @version 1.0.7
 */
#include "pantalla.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "nvs_flash.h"

enum { MISSING=21, OK=22, ALERTA=25, CS_LORA=5, CS_TFT=15, LUZ_TFT=27 };
typedef struct { uint8_t mac[6]; char line[251]; } packet_t;
static QueueHandle_t packets;
static uint8_t robot[6];
static char robot_version[16];
static int64_t version_rx;
static bool paired, active;
static aviso_t aviso;
static int64_t last_rx, last_pc;
static int64_t now_ms(void) { return esp_timer_get_time()/1000; }

static void receive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (len < 5 || len > 250) return;
    int commas=0;
    for (int i=0;i<len;i++) {
        if (data[i]<32 || data[i]>126) return;
        commas += data[i]==',';
    }
    bool eb=!memcmp(data,"EB1,",4);
    if(eb && commas!=16 && commas!=18 && commas!=19) return;
    if(!eb && memcmp(data,"MAG,",4) && memcmp(data,"CALR ",5) &&
       !(len>7 && len<23 && !memcmp(data,"ROBOTV ",7))) return;
    packet_t p;
    memcpy(p.mac, info->src_addr, 6);
    memcpy(p.line,data,len);
    p.line[len]=0;
    xQueueSend(packets,&p,0);
}

static void telemetry(packet_t *p) {
    if(strncmp(p->line,"EB1,",4)) {
        if(!paired || memcmp(p->mac,robot,6)) return;
        if(!strncmp(p->line,"ROBOTV ",7)) {
            strlcpy(robot_version,p->line+7,sizeof robot_version);
            version_rx=now_ms();
        } else puts(p->line);
        return;
    }
    if (!paired) {
        esp_now_peer_info_t peer={.channel=1,.ifidx=WIFI_IF_STA};
        memcpy(peer.peer_addr,p->mac,6);
        if (esp_now_add_peer(&peer)!=ESP_OK) return;
        memcpy(robot,p->mac,6);
        paired=true;
    }
    if (memcmp(p->mac,robot,6)) return;
    last_rx=now_ms();
    bool limite=strstr(p->line,",LIMITE_IZQUIERDO,") || strstr(p->line,",LIMITE_DERECHO,") ||
                strstr(p->line,",LIMITE_AMBOS,");
    bool alto=strstr(p->line,",ALTO,PAUSA,")!=NULL;
    if (alto) active=false;
    bool reposo_normal=strstr(p->line,",QUIETO,RUMBO_LISTO,") || strstr(p->line,",QUIETO,LISTO,") || strstr(p->line,",QUIETO,ARRANQUE,") || strstr(p->line,",QUIETO,CALIBRADO,") ||
                       strstr(p->line,",QUIETO,FIN_GIRO,") || strstr(p->line,",QUIETO,FIN_MANIOBRA,") ||
                       strstr(p->line,",QUIETO,FIN_DESPEJE,");
    aviso=AVISO_NORMAL;
    if (limite) aviso=AVISO_LIMITE;
    else if (alto || (strstr(p->line,",QUIETO,") && !reposo_normal) || strstr(p->line,",SIN_ECO_VALIDO,"))
        aviso=AVISO_ALERTA;
    static int64_t next_version;
    if(last_rx>=next_version) {
        const char msg[]="BASEV " BASE_VERSION;
        esp_now_send(robot,(const uint8_t*)msg,sizeof msg-1);
        next_version=last_rx+1000;
    }
    pantalla_actualizar(p->line,aviso,last_rx-version_rx<3500?robot_version:"");
    puts(p->line);
}

static void command(const char *line) {
    if (!paired) return;
    static const char *const movimientos[]={"INICIAR","ADELANTE","ATRAS","IZQUIERDA","DERECHA",
        "CAL_MAG","ADEL_CONT","ATRAS_CONT","GIRO 90","GIRO -90","APUNTAR NORTE","APUNTAR SUR","APUNTAR ESTE","APUNTAR OESTE"};
    if (!strcmp(line,"ALTO")) active=false;
    else if (!strcmp(line,"LATIDO")) {
        if (!active) return;
        last_pc=now_ms();
    } else {
        if (now_ms()-last_rx>=1000) return;
        bool mover=false;
        for (size_t i=0;i<sizeof movimientos/sizeof movimientos[0];i++)
            if (!strcmp(line,movimientos[i])) mover=true;
        if (mover) {active=true;last_pc=now_ms();}
        else if (strncmp(line,"MAGSET ",7) && strcmp(line,"ORIGEN") && strcmp(line,"POTENCIA 70") &&
                 strcmp(line,"POTENCIA 85") && strcmp(line,"POTENCIA 100")) return;
    }
    char msg[160];
    int len=snprintf(msg,sizeof msg,"EB1 %s",line);
    if (esp_now_send(robot,(const uint8_t*)msg,len)!=ESP_OK) puts("BASE ERROR_ENVIO");
}

void app_main(void) {
    const gpio_config_t pins={.pin_bit_mask=(1ULL<<MISSING)|(1ULL<<OK)|(1ULL<<ALERTA)|
        (1ULL<<CS_LORA)|(1ULL<<CS_TFT)|(1ULL<<LUZ_TFT),.mode=GPIO_MODE_OUTPUT};
    gpio_set_level(CS_LORA,1);
    gpio_set_level(CS_TFT,1);
    ESP_ERROR_CHECK(gpio_config(&pins));
    gpio_set_level(MISSING,1);
    esp_err_t err=nvs_flash_init();
    if (err==ESP_ERR_NVS_NO_FREE_PAGES || err==ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err=nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg=WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(1,WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_now_init());
    packets=xQueueCreate(16,sizeof(packet_t));
    configASSERT(packets);
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0,512,0,0,NULL,0));
    pantalla_iniciar();
    ESP_ERROR_CHECK(esp_now_register_recv_cb(receive));
    setvbuf(stdout,NULL,_IONBF,0);
    char line[144];
    size_t used=0;
    bool overflow=false;
    while (true) {
        packet_t p;
        if (xQueueReceive(packets,&p,pdMS_TO_TICKS(20))) telemetry(&p);
        bool fresh=paired && now_ms()-last_rx<1000;
        if (active && (!fresh || now_ms()-last_pc>=800)) command("ALTO");
        gpio_set_level(MISSING,fresh ? aviso==AVISO_LIMITE : (now_ms()/500)%2==0);
        gpio_set_level(OK,fresh);
        gpio_set_level(ALERTA,fresh && aviso==AVISO_ALERTA);
        uint8_t buf[64];
        int n=uart_read_bytes(UART_NUM_0,buf,sizeof buf,0);
        for (int i=0;i<n;i++) {
            if (buf[i]=='\n') {
                line[used]=0;
                if (!overflow) command(line);
                used=0;
                overflow=false;
            } else if (buf[i]!='\r') {
                if (used<sizeof line-1) line[used++]=(char)buf[i];
                else overflow=true;
            }
        }
    }
}
