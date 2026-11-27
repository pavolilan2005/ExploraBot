/**
 * @file link.c
 * @version 1.0.27
 * @brief Control por UART, ESP-NOW y panel web local con telemetría.
 */
#include "link.h"
#include "config.h"
#include "robot.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static const uint8_t broadcast[]={255,255,255,255,255,255};
static uint8_t owner[6];
static uint32_t heartbeat,base_seen;
static char base_version[16];
void radio_text(const char *message) {
    esp_now_send(broadcast,(const uint8_t*)message,strlen(message));
}
static bool paired,stopped;
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t commands;
/**
 * @brief Da prioridad a ALTO y encola las demás órdenes si hay espacio.
 * @param order Orden recibida y argumento angular.
 * @return Verdadero si se aceptó la orden.
 */
static bool enqueue(robot_command_t order) {
    if(order.id==STOP) {
        portENTER_CRITICAL(&lock); stopped=true; portEXIT_CRITICAL(&lock);
        return true;
    }
    return xQueueSend(commands,&order,0)==pdTRUE;
}
/** @brief Encola una orden sin argumento angular. */
static void submit(enum command c) {enqueue((robot_command_t){.id=c});}
robot_command_t next_command(void) {
    portENTER_CRITICAL(&lock); bool stop=stopped; stopped=false; portEXIT_CRITICAL(&lock);
    if(stop) {xQueueReset(commands); return (robot_command_t){.id=STOP};}
    robot_command_t order={.id=NONE}; xQueueReceive(commands,&order,0); return order;
}
uint32_t last_heartbeat(void) {
    portENTER_CRITICAL(&lock); uint32_t t=heartbeat; portEXIT_CRITICAL(&lock); return t;
}
/**
 * @brief Compara una trama completa con una orden de texto.
 * @param data Bytes recibidos.
 * @param len Longitud en bytes.
 * @param s Texto esperado con terminador nulo.
 * @return Verdadero si la longitud y el contenido coinciden.
 */
static bool matches(const uint8_t *data,int len,const char *s) {
    return len==(int)strlen(s) && memcmp(data,s,len)==0;
}
/**
 * @brief Procesa ALTO y actualiza el latido al recibir inicio o latido de la base asociada.
 * @param info Metadatos con la MAC de origen.
 * @param data Contenido de la trama.
 * @param len Longitud en bytes.
 */
static const struct {const char *name; robot_command_t order;} buttons[]={
        {"INICIAR",{.id=START_USB}}, {"ALTO",{.id=STOP}},
        {"ADEL_CONT",{.id=FORWARD_CONT}}, {"ATRAS_CONT",{.id=REVERSE_CONT}},
        {"POTENCIA 70",{.id=SET_POWER,.degrees=70}}, {"POTENCIA 85",{.id=SET_POWER,.degrees=85}}, {"POTENCIA 100",{.id=SET_POWER,.degrees=100}},
        {"ADELANTE",{.id=FORWARD_USB}}, {"ATRAS",{.id=REVERSE_USB}},
        {"IZQUIERDA",{.id=LEFT_USB}}, {"DERECHA",{.id=RIGHT_USB}},
        {"APUNTAR NORTE",{.id=POINT_CARDINAL,.degrees=0}},
        {"APUNTAR SUR",{.id=POINT_CARDINAL,.degrees=180}},
        {"APUNTAR ESTE",{.id=POINT_CARDINAL,.degrees=-90}},
        {"APUNTAR OESTE",{.id=POINT_CARDINAL,.degrees=90}},
        {"ORIGEN",{.id=SET_ORIGIN}}, {"GIRO 90",{.id=ANGLE_USB,.degrees=90}}, {"GIRO -90",{.id=ANGLE_USB,.degrees=-90}}
    };
static void received(const esp_now_recv_info_t *info,const uint8_t *data,int len) {
    if(len>6 && len<21 && !memcmp(data,"BASEV ",6)) {
        if(paired && memcmp(owner,info->src_addr,6)) return;
        char version[16]={0};
        memcpy(version,data+6,len-6);
        if(strspn(version,"0123456789.")!=(size_t)(len-6)) return;
        uint32_t stamp=now_ms();
        portENTER_CRITICAL(&lock);
        memcpy(base_version,version,sizeof version); base_seen=stamp;
        portEXIT_CRITICAL(&lock);
        return;
    }
    if(matches(data,len,"EB1 ALTO")) {submit(STOP); return;}
    if(len<5 || memcmp(data,"EB1 ",4)) return;
    robot_command_t order={0};
    bool pulse=matches(data,len,"EB1 LATIDO");
    if(!pulse) {
        if(matches(data,len,"EB1 CAL_MAG")) order.id=CAL_MAG_USB;
        if(len==11+2*(int)sizeof(order.cal) && !memcmp(data,"EB1 MAGSET ",11)) {
            if(!paired || memcmp(owner,info->src_addr,6)) return;
            for(size_t i=0;i<sizeof(order.cal);i++) {
                char pair[3]={(char)data[11+2*i],(char)data[12+2*i],0};
                if(strspn(pair,"0123456789abcdef")!=2) return;
                ((uint8_t*)&order.cal)[i]=(uint8_t)strtoul(pair,NULL,16);
            }
            order.id=SAVE_MAG;
        }
        for(size_t i=0;i<sizeof buttons/sizeof buttons[0];i++)
            if(matches(data+4,len-4,buttons[i].name)) {order=buttons[i].order;break;}
        if(order.id==NONE) return;
        if(order.id==START_USB) order.id=START_RADIO;
        order.radio=true;
        if(!paired) {memcpy(owner,info->src_addr,6);paired=true;}
    }
    if(!paired || memcmp(owner,info->src_addr,6)) return;
    portENTER_CRITICAL(&lock); heartbeat=now_ms(); portEXIT_CRITICAL(&lock);
    if(!pulse) enqueue(order);
}
/**
 * @brief Lee órdenes de UART0 hasta CR o LF y descarta las líneas demasiado largas.
 * @param arg Argumento de FreeRTOS, sin uso.
 */
static void console(void *arg) {
    char line[32]; size_t n=0; bool overflow=false;
    for(;;) {
        uint8_t b;
        if(uart_read_bytes(UART_NUM_0,&b,1,pdMS_TO_TICKS(50))!=1) continue;
        if(b!='\r' && b!='\n') {
            if(n<sizeof(line)-1) line[n++]=b; else overflow=true;
            continue;
        }
        line[n]=0;
        if(n && !overflow) {
            static const struct { const char *name; enum command id; } orders[]={
                {"CAL_MAG",CAL_MAG_USB},
                {"INICIAR",START_USB},{"ALTO",STOP},{"CAL",CAL},{"GUARDAR",SAVE},{"ESTADO",STATUS},{"NORTE",SET_NORTH},{"ORIGEN",SET_ORIGIN},
                {"ADELANTE",FORWARD_USB},{"ATRAS",REVERSE_USB},{"IZQUIERDA",LEFT_USB},{"DERECHA",RIGHT_USB}
            };
            bool found=false;
            if(!strncmp(line,"GIRO ",5)) {
                char *end;
                long degrees=strtol(line+5,&end,10);
                if(*end || !degrees || degrees < -180 || degrees > 180 || labs(degrees)<5)
                    puts("Usa GIRO 90 (izquierda) o GIRO -90 (derecha), de 5 a 180 grados.");
                else {
                    robot_command_t order={.id=ANGLE_USB,.degrees=(int)degrees};
                    if(xQueueSend(commands,&order,0)!=pdTRUE) puts("Cola llena.");
                }
                found=true;
            }
            for(size_t i=0;i<sizeof orders/sizeof orders[0];i++)
                if(!strcmp(line,orders[i].name)) {submit(orders[i].id); found=true; break;}
            if(!found) puts("Comandos: CAL CAL_MAG GUARDAR ESTADO NORTE ORIGEN INICIAR ALTO ADELANTE ATRAS IZQUIERDA DERECHA GIRO <grados>");
        }
        n=0; overflow=false;
    }
}
/** @brief Última trama de estado para el panel local. */
static char web_status[280];
/** @brief Identificador de la pestaña que mantiene la marcha continua. */
static uint32_t web_controller(httpd_req_t *req) {
    char id[9],*end;
    if(httpd_req_get_hdr_value_str(req,"X-Control",id,sizeof id)!=ESP_OK || strlen(id)!=8 ||
       strspn(id,"0123456789abcdef")!=8) return 0;
    return (uint32_t)strtoul(id,&end,16);
}
extern const char panel_html[] asm("_binary_panel_html_start");

/** @brief Sirve la página de control integrada en la aplicación. */
static esp_err_t page(httpd_req_t *req) {
    httpd_resp_set_type(req,"text/html; charset=utf-8");
    return httpd_resp_sendstr(req,panel_html);
}
/** @brief Devuelve una instantánea coherente de la telemetría EB1. */
static esp_err_t status_page(httpd_req_t *req) {
    uint32_t id=web_controller(req);
    if(id) enqueue((robot_command_t){.id=WEB_KEEPALIVE,.controller=id});
    char snapshot[sizeof web_status];
    portENTER_CRITICAL(&lock);
    memcpy(snapshot,web_status,sizeof snapshot);
    char version[sizeof base_version];
    memcpy(version,base_version,sizeof version);
    uint32_t seen=base_seen;
    portEXIT_CRITICAL(&lock);
    httpd_resp_set_hdr(req,"X-Robot-Version",ROBOT_VERSION);
    httpd_resp_set_hdr(req,"X-Base-Version",seen && now_ms()-seen<3500?version:"");
    httpd_resp_set_hdr(req,"Cache-Control","no-store");
    httpd_resp_set_type(req,"text/plain");
    return httpd_resp_sendstr(req,snapshot);
}
/** @brief Valida una pulsación del panel y entrega la orden al control de movimiento. */
static esp_err_t button(httpd_req_t *req) {
    char name[16], header[4];
    size_t length=req->content_len;
    if(!length || length>=sizeof name ||
       httpd_req_get_hdr_value_str(req,"X-ExploraBot",header,sizeof header)!=ESP_OK ||
       strcmp(header,"1"))
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Peticion invalida");
    for(size_t used=0;used<length;) {
        int n=httpd_req_recv(req,name+used,length-used);
        if(n<=0) return ESP_FAIL;
        used+=(size_t)n;
    }
    for(size_t i=0;i<sizeof buttons/sizeof buttons[0];i++) {
        if(!matches((const uint8_t*)name,length,buttons[i].name)) continue;
        robot_command_t order=buttons[i].order;
        if(order.id==FORWARD_CONT || order.id==REVERSE_CONT) {
            order.controller=web_controller(req);
            if(!order.controller) return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Falta controlador");
        }
        if(!enqueue(order)) {
            httpd_resp_set_status(req,"503 Service Unavailable");
            return httpd_resp_sendstr(req,"Cola llena");
        }
        return httpd_resp_sendstr(req,"Orden recibida");
    }
    return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Orden desconocida");
}
/** @brief Publica los controles y el estado en el servidor HTTP local. */
static void start_panel(void) {
    httpd_config_t cfg=HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable=true;
    httpd_handle_t server=NULL;
    ESP_ERROR_CHECK(httpd_start(&server,&cfg));
    const httpd_uri_t routes[]={
        {.uri="/",.method=HTTP_GET,.handler=page},
        {.uri="/estado",.method=HTTP_GET,.handler=status_page},
        {.uri="/orden",.method=HTTP_POST,.handler=button}
    };
    for(size_t i=0;i<sizeof routes/sizeof routes[0];i++)
        ESP_ERROR_CHECK(httpd_register_uri_handler(server,&routes[i]));
}
void link_init(void) {
    commands=xQueueCreate(12,sizeof(robot_command_t)); configASSERT(commands);
    uart_config_t serial={.baud_rate=115200,.data_bits=UART_DATA_8_BITS,
        .parity=UART_PARITY_DISABLE,.stop_bits=UART_STOP_BITS_1,
        .flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0,&serial));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_0,1,3,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0,512,0,0,NULL,0));
    xTaskCreate(console,"consola",3072,NULL,4,NULL);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *ap=esp_netif_create_default_wifi_ap();
    configASSERT(ap);
    wifi_init_config_t wifi=WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wifi));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    wifi_config_t ap_config={.ap={
        .ssid="ExploraBot",.password="ExploraBot32",.channel=RADIO_CHANNEL,
        .authmode=WIFI_AUTH_WPA2_PSK,.max_connection=3
    }};
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP,&ap_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_ERROR_CHECK(esp_now_init());
    esp_now_peer_info_t peer={.channel=RADIO_CHANNEL,.ifidx=WIFI_IF_STA};
    memcpy(peer.peer_addr,broadcast,6);
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(received));
    start_panel();
    esp_netif_ip_info_t ip;
    ESP_ERROR_CHECK(esp_netif_get_ip_info(ap,&ip));
    printf("Panel ExploraBot: http://" IPSTR "/\n",IP2STR(&ip.ip));
}
void transmit(const char *message,float speed_cms,int power_percent) {
    size_t len=strlen(message);
    char snapshot[sizeof web_status];
    int used=snprintf(snapshot,sizeof snapshot,"%s,%.1f,%d",message,speed_cms,power_percent);
    if(used>=0 && used<(int)sizeof snapshot) {
        portENTER_CRITICAL(&lock);
        memcpy(web_status,snapshot,(size_t)used+1);
        portEXIT_CRITICAL(&lock);
    }
    esp_now_send(broadcast,(const uint8_t*)message,len);
}
