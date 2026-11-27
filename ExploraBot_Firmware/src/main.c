/**
 * @file main.c
 * @version 1.0.30
 * @brief Control de movimiento, calibración de ruedas, odometría y telemetría EB1.
 */
#include "robot.h"
#include "config.h"
#include "link.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <inttypes.h>

/** @brief Fases de calibración, recorrido autónomo y maniobra manual. */
enum state {IDLE, CALIBRATING, ADVANCE, BRAKE, TURN, MANUAL, MAG_CAPTURE, ANGLE_TURN, SETTLING, WAIT_ECHO, STOP_HOLD};
static const char *names[]={"QUIETO","CALIBRACION","AVANCE","FRENADO","GIRO","MANUAL","CAL_MAG","GIRO_USB","REPOSO_GIRO","ESPERA_ECO","ALTO"};
#define STOP_HOLD_MS 2000U
/** @brief Estado que identifica el giro activo y su destino después del reposo. */
static enum state turn_mode;
static int target_deg;
static bool cardinal_active;
static int cardinal_goal;
static unsigned cardinal_corrections;
#define CARDINAL_TOLERANCE_DEG 4.f
static float initial_mag,gyro_turn,encoder_turn;
/** @brief Último avance angular confirmado por el MPU en el sentido solicitado, en grados. */
static float progress_deg;
/** @brief Instante del último avance de al menos dos grados, en ms. */
static uint32_t progress_ms;
/** @brief Tolerancia final del giro relativo al MPU, en grados. */
#define TURN_TOLERANCE_DEG 1.0f
/** @brief Correcciones cortas después del frenado principal. */
static unsigned trim_count;
static int trim_sign;
static uint32_t trim_limit_ms, last_rotation_ms;
static int manual_left,manual_right, power_percent=100;
static bool manual_continuous;
static uint32_t manual_controller, web_seen;
static float speed_cms=NAN,speed_distance;
static uint32_t speed_since;
static enum state state;
static bool remote, calibrated, aligned;
static float cpr[2],x_mm,y_mm,yaw,reference,mount_offset;
static int32_t baseline[2],previous[2];
static nvs_handle_t storage;
/** @brief La incertidumbre por manipulación persiste hasta confirmar un punto de referencia. */
static bool xy_uncertain;
static uint32_t disturbance_since,last_imu_check,last_disturbance;

/** @brief Retira las coordenadas de la telemetría hasta que se restablezca el origen. */
static void lose_position(void) {
    if(!xy_uncertain) puts("POSICION INCIERTA");
    xy_uncertain=true;
}

static uint32_t entered,last_motion[2],last_mag;
/** @brief Espera máxima en reposo para recuperar el sonar en el recorrido autónomo, en ms. */
#define ECHO_RECOVERY_MS 2000U
static const char *reason="ARRANQUE";
/** @brief Tres muestras distintas y recientes en una misma orientación. */
typedef struct {int mm[3]; uint32_t stamp[3]; unsigned count;} range_window_t;
static range_window_t front_window,side_window[2];
/** @brief Salidas relativas a la orientación de entrada: frente=0, izquierda=1, regreso=2, derecha=3. */
static unsigned corner_tried;
static int corner_heading;
static float corner_travel;
/** @brief Distancia lateral de corte en ambos ToF, medida desde el sensor en milímetros. */
#define SIDE_STOP_MM 60
static bool side_blocked[2];
static unsigned recovery_sides;
#define SIDE_BRAKE_MARGIN_MM 20
#define CORNER_CLEAR_MM 200.f

/** @brief Devuelve la mediana de tres lecturas válidas de los últimos 350 ms posteriores al frenado. */
static int median_range(range_window_t *w,int mm,uint32_t stamp,uint32_t now) {
    if(mm>0 && stamp && (int32_t)(stamp-entered)>0 && now-stamp<=350 &&
       (!w->count || stamp!=w->stamp[w->count-1])) {
        if(w->count==3) {
            for(unsigned i=1;i<3;i++) {w->mm[i-1]=w->mm[i];w->stamp[i-1]=w->stamp[i];}
            w->count--;
        }
        unsigned i=w->count++;
        w->mm[i]=mm; w->stamp[i]=stamp;
    }
    if(w->count<3 || now-w->stamp[0]>350) return -1;
    int a=w->mm[0], b=w->mm[1], c=w->mm[2];
    if(a>b) {int t=a;a=b;b=t;}
    return c<a?a:(c>b?b:c);
}
#define DEG (0.0174532925199433f)
/**
 * @brief Comprueba que la muestra tenga una marca válida y siga vigente.
 * @param now Tiempo actual en ms.
 * @param stamp Instante de adquisición en ms.
 * @param limit Antigüedad máxima en ms.
 * @return Verdadero si la marca es distinta de cero y está dentro del límite.
 */
static bool fresh(uint32_t now,uint32_t stamp,uint32_t limit) {return stamp && now-stamp<=limit;}
/** @brief Indica referencia adquirida y muestra QMC vigente, en cualquier rumbo. */
static void update_north_led(const sensors_t *s,uint32_t now) {
    static bool lit;
    bool valid=aligned && s->mag_online && fresh(now,s->magnetic_ms,100) &&
               s->mag_sample_ms==s->magnetic_ms;
    if(lit!=valid) {
        ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_2,valid));
        lit=valid;
    }
}
/**
 * @brief Reduce un ángulo a su valor principal.
 * @param a Ángulo en radianes.
 * @return Ángulo entre −π y π radianes.
 */
static float wrap(float a) {return remainderf(a,2*M_PI);}
/** @brief Orienta el mapa local en la nueva referencia, conservando el origen físico. */
static void orient_map(float heading) {
    float delta=wrap(heading-yaw), c=cosf(delta), sn=sinf(delta);
    float x=x_mm*c-y_mm*sn;
    y_mm=x_mm*sn+y_mm*c;
    x_mm=x;
    yaw=heading;
    aligned=true;
}

/** @brief Referencia de cinco muestras QMC distintas y estables con el chasis en reposo. */
static unsigned north_samples;
static float mean_mag;

/** @brief Adquiere el norte al arranque y corrige en reposo el rumbo ya alineado. */
static void update_north(const sensors_t *s,uint32_t now) {
    if(state!=IDLE || now-entered<300 || now-last_motion[0]<200 || now-last_motion[1]<200 ||
       (fresh(now,s->gyro_ms,80) && s->accel_delta_g>0.12f) ||
       !fresh(now,s->magnetic_ms,100) || s->mag_sample_ms!=s->magnetic_ms ||
       (fresh(now,s->gyro_ms,80) && fabsf(s->gyro_dps)>3.f)) {
        north_samples=0;
        return;
    }
    if(last_mag==s->magnetic_ms) return;
    last_mag=s->magnetic_ms;
    float mag=s->magnetic_deg*DEG;
    if(!north_samples || fabsf(wrap(mag-mean_mag))>5*DEG) {
        mean_mag=mag;
        north_samples=1;
        return;
    }
    if(north_samples<5) north_samples++;
    mean_mag=wrap(mean_mag+wrap(mag-mean_mag)/north_samples);
    if(north_samples<5) return;
    float heading=wrap(mean_mag+mount_offset);
    if(!aligned) {
        orient_map(heading);
        printf("NORTE ADQUIRIDO rumbo=%.1f grados\n",yaw/DEG);
    } else {
        float error=wrap(heading-yaw);
        if(fabsf(error)<12*DEG) yaw+=0.03f*error;
    }
}
/**
 * @brief Detiene ambos motores y registra la transición y el inicio de la vigilancia de ruedas.
 * @param s Nuevo estado.
 * @param t Instante de transición en ms.
 * @param why Motivo que se comunica en consola y telemetría.
 */
static void enter(enum state s,uint32_t t,const char *why) {
    motor(0,0);
    if(s==WAIT_ECHO || s==BRAKE) {
        front_window.count=side_window[0].count=side_window[1].count=0;
    }
    if(s!=ANGLE_TURN && s!=SETTLING) cardinal_active=false;
    state=s; entered=t; reason=why;
    last_motion[0]=last_motion[1]=t;
    printf("%s %s\n",names[s],why);
}
/**
 * @brief Indica si está activa una maniobra manual o una fase del recorrido autónomo.
 * @return Verdadero también durante el frenado previo al giro.
 */
static bool moving(void) {return state==ADVANCE || state==TURN || state==BRAKE || state==MANUAL || state==ANGLE_TURN || state==SETTLING || state==WAIT_ECHO;}
/**
 * @brief Valida la escala firmada de un encoder.
 * @param v Cuentas por revolución.
 * @return Verdadero si la magnitud es finita y está entre 16 y 20000 inclusive.
 */
static bool valid_cpr(float v) {return isfinite(v) && fabsf(v)>=16 && fabsf(v)<=20000;}
/** @brief Inicia la medición relativa desde el chasis frenado para un giro manual o de evasión. */
static void start_turn(enum state mode,int degrees,const sensors_t *s,uint32_t now) {
    if(!fresh(now,s->gyro_ms,80)) {enter(IDLE,now,"MPU_SIN_DATOS");return;}
    turn_mode=mode;
    target_deg=degrees;
    initial_mag=fresh(now,s->magnetic_ms,100)?s->magnetic_deg:NAN;
    gyro_turn=encoder_turn=progress_deg=0;
    progress_ms=last_rotation_ms=now;
    trim_count=0;
    reference=yaw+degrees*DEG;
    enter(mode,now,mode==TURN?"OBSTACULO":"USB");
}
/**
 * @brief Procesa una orden según el estado de movimiento y calibración.
 * @param order Orden pendiente y ángulo solicitado.
 * @param count Cuentas acumuladas de ambas ruedas.
 * @param now Tiempo actual en ms.
 * @param sensors Estado de inicialización y disponibilidad del magnetómetro.
 */
static bool valid_mag_cal(const mag_cal_t *v) {
    for(int i=0;i<3;i++) {
        if(!isfinite(v->b[i]) || fabsf(v->b[i])>1000) return false;
        for(int j=0;j<3;j++) if(!isfinite(v->a[i][j]) || fabsf(v->a[i][j])>100 ||
            fabsf(v->a[i][j]-v->a[j][i])>0.001f) return false;
    }
    const float (*a)[3]=v->a;
    float minor=a[0][0]*a[1][1]-a[0][1]*a[1][0];
    float det=minor*a[2][2]+a[0][1]*a[1][2]*a[2][0]+a[0][2]*a[1][0]*a[2][1]
             -a[0][2]*a[1][1]*a[2][0]-a[0][0]*a[1][2]*a[2][1];
    return a[0][0]>0 && minor>0 && det>0 && v->minimum>=0 &&
           v->maximum>v->minimum && v->maximum<2000;
}
static void command(robot_command_t order,const int32_t count[2],uint32_t now,const sensors_t *sensors) {
    enum command cmd=order.id;
    bool ready=sensors->ready;
    if(cmd==STOP) {
        remote=false;
        manual_controller=0;
        if(state!=STOP_HOLD) enter(STOP_HOLD,now,"PAUSA");
        return;
    }
    if(state==STOP_HOLD && now-entered>=STOP_HOLD_MS) {
        // El chasis ya lleva dos segundos frenado; conservar sus tiempos de reposo.
        state=IDLE;
        reason="LISTO";
        puts("QUIETO LISTO");
    }
    if(cmd==STATUS) {
        printf("%s %s ticks=%" PRId32 ",%" PRId32 " CPR firmado=%.2f,%.2f\n",
               names[state],reason,count[0],count[1],cpr[0],cpr[1]);
        for(int i=0;i<2;i++) {
            uint32_t t=sensors->tof_ms[i];
            const char *lado=i?"DER":"IZQ";
            if(!t) {printf("TOF %s SIN_MUESTRA\n",lado);continue;}
            printf("TOF %s bruto_mm=%d estado_hw=%d usado_mm=%d edad_ms=%" PRIu32 "\n",
                   lado,sensors->tof_raw_mm[i],sensors->tof_status[i],
                   fresh(now,t,250)?sensors->tof_mm[i]:-1,now-t);
        }
        return;
    }
    if(state==STOP_HOLD) return;
    if(cmd==SET_POWER) {power_percent=order.degrees;return;}
    if(cmd==WEB_KEEPALIVE) {
        if(state==MANUAL && manual_controller==order.controller) web_seen=now;
        return;
    }
    if(cmd==SET_ORIGIN) {
        if(state!=IDLE || !ready || !calibrated || now-entered<300 ||
           now-last_motion[0]<200 || now-last_motion[1]<200 ||
           now-last_disturbance<300 || (fresh(now,sensors->gyro_ms,80) &&
           (sensors->accel_delta_g>0.12f || fabsf(sensors->gyro_dps)>3.f))) {
            puts("ORIGEN requiere chasis quieto, horizontal y CPR calibradas.");return;
        }
        x_mm=y_mm=0;
        xy_uncertain=false;
        puts("ORIGEN CONFIRMADO");return;
    }
    if(cmd==SET_NORTH) {
        if(state!=IDLE || north_samples<5 || !fresh(now,last_mag,100)) {
            puts("NORTE requiere chasis quieto y QMC estable."); return;
        }
        float offset=wrap(-mean_mag);
        if(nvs_set_blob(storage,"north_offset",&offset,sizeof offset)!=ESP_OK || nvs_commit(storage)!=ESP_OK) {
            puts("Fallo al guardar NORTE."); return;
        }
        mount_offset=offset;
        orient_map(0);
        puts("NORTE GUARDADO"); return;
    }
    if(cmd==SAVE_MAG) {
        if(state!=MAG_CAPTURE || !remote || !order.radio) {radio_text("CALR FUERA_DE_CAPTURA");return;}
        if(!valid_mag_cal(&order.cal)) {radio_text("CALR INVALIDA");return;}
        if(nvs_set_blob(storage,"mag_cal_v1",&order.cal,sizeof order.cal)!=ESP_OK ||
           nvs_commit(storage)!=ESP_OK) {radio_text("CALR ERROR_NVS");return;}
        sensors_set_mag_cal(&order.cal);
        aligned=false; north_samples=0;
        radio_text("CALR GUARDADA");
        return;
    }
    if(cmd==CAL_MAG_USB) {
        if(state==MAG_CAPTURE) return;
        if(state!=IDLE) {if(order.radio) radio_text("CALR OCUPADO");puts("CAL_MAG OCUPADO");return;}
        if(!ready) {if(order.radio) radio_text("CALR ESPERA");puts("CAL_MAG ESPERA");return;}
        if(!sensors->mag_online) {if(order.radio) radio_text("CALR SIN_QMC");puts("CAL_MAG SIN_QMC");return;}
        remote=order.radio;
        enter(MAG_CAPTURE,now,remote?"RADIO":"USB");return;
    }
    if(state==MAG_CAPTURE) return;
    if(cmd==ANGLE_USB || cmd==POINT_CARDINAL) {
        if(state!=IDLE || now-entered<400) {puts("Espera en QUIETO antes del giro.");return;}
        if(!calibrated || !fresh(now,sensors->gyro_ms,80)) {puts("GIRO requiere CPR y MPU activos.");return;}
        int degrees=order.degrees;
        if(cmd==POINT_CARDINAL) {
            if(!aligned || north_samples<5 || !fresh(now,last_mag,100) ||
               !fresh(now,sensors->magnetic_ms,100) || sensors->mag_sample_ms!=sensors->magnetic_ms) {
                enter(IDLE,now,"ESPERA_NORTE");return;
            }
            float error=wrap(degrees*DEG-mean_mag-mount_offset)/DEG;
            if(fabsf(error)<=CARDINAL_TOLERANCE_DEG) {enter(IDLE,now,"RUMBO_LISTO");return;}
            cardinal_goal=degrees;
            cardinal_corrections=0;
            cardinal_active=true;
            degrees=(int)lroundf(error);
        }
        remote=order.radio;
        start_turn(ANGLE_TURN,degrees,sensors,now);
        return;
    }
    if(cmd==FORWARD_USB || cmd==REVERSE_USB || cmd==LEFT_USB || cmd==RIGHT_USB || cmd==FORWARD_CONT || cmd==REVERSE_CONT) {
        if(!ready) {puts("Espera a que termine la inicializacion de sensores.");return;}
        if(state!=IDLE) {puts("Envia ALTO antes de la siguiente maniobra.");return;}
        remote=order.radio;
        manual_continuous=cmd==FORWARD_CONT || cmd==REVERSE_CONT;
        manual_controller=order.controller;
        web_seen=now;
        recovery_sides=(side_blocked[0]?1u:0u)|(side_blocked[1]?2u:0u);
        if(cmd==FORWARD_USB || cmd==FORWARD_CONT) recovery_sides=0;
        switch(cmd) {
            case FORWARD_CONT: manual_left=manual_right=DRIVE_PWM; enter(MANUAL,now,"ADEL_CONT");break;
            case REVERSE_CONT: manual_left=manual_right=-DRIVE_PWM; enter(MANUAL,now,"ATRAS_CONT");break;
            case FORWARD_USB: manual_left=manual_right=DRIVE_PWM; enter(MANUAL,now,"ADELANTE"); break;
            case REVERSE_USB: manual_left=manual_right=-DRIVE_PWM; enter(MANUAL,now,"ATRAS"); break;
            case LEFT_USB: manual_left=-TURN_PWM; manual_right=TURN_PWM; enter(MANUAL,now,"IZQUIERDA"); break;
            default: manual_left=TURN_PWM; manual_right=-TURN_PWM; enter(MANUAL,now,"DERECHA"); break;
        }
        return;
    }
    if(cmd==CAL && !moving()) {
        enter(CALIBRATING,now,"Gira CADA rueda 5 vueltas hacia adelante y envia GUARDAR");
        baseline[0]=count[0]; baseline[1]=count[1]; return;
    }
    if(cmd==SAVE && state==CALIBRATING) {
        float measured[]={(count[0]-baseline[0])/5.f,(count[1]-baseline[1])/5.f};
        if(!valid_cpr(measured[0]) || !valid_cpr(measured[1])) {puts("Faltan cuentas: comprueba ambos encoders.");return;}
        if(nvs_set_blob(storage,"cpr",measured,sizeof measured)!=ESP_OK || nvs_commit(storage)!=ESP_OK) {
            puts("Fallo al guardar en NVS.");return;
        }
        cpr[0]=measured[0];cpr[1]=measured[1];calibrated=true;
        x_mm=y_mm=0;
        printf("CPR guardadas: izquierda %.2f, derecha %.2f\n",cpr[0],cpr[1]);
        enter(IDLE,now,"CALIBRADO");return;
    }
    if((cmd==START_USB || cmd==START_RADIO) && state==IDLE) {
        if(!ready) {puts("Espera a que termine la inicializacion de sensores.");return;}
        if(!calibrated) {puts("Ejecuta CAL antes de INICIAR.");return;}
        corner_tried=0;corner_heading=0;corner_travel=0;remote=cmd==START_RADIO;reference=yaw;
        enter(ADVANCE,now,remote?"RADIO":"USB");
    }
}
/**
 * @brief Integra las ruedas y el giro en la pose del mapa y aplica la corrección magnética en reposo.
 * @param s Última instantánea de sensores.
 * @param count Cuentas acumuladas izquierda y derecha.
 * @param dt Intervalo desde la actualización anterior en segundos.
 * @param now Tiempo actual en ms.
 */
static uint32_t encoder_pulse_ms[2];
static void odometry(const sensors_t *s,const int32_t count[2],float dt,uint32_t now) {
    float dist[2]={};
    for(int i=0;i<2;i++) {
        int32_t delta=count[i]-previous[i]; previous[i]=count[i];
        if(delta) encoder_pulse_ms[i]=last_motion[i]=now;
        if(calibrated && state!=CALIBRATING) dist[i]=delta*M_PI*WHEEL_MM/cpr[i];
    }
    bool imu_ok=fresh(now,s->gyro_ms,80);
    bool wheels_still=now-last_motion[0]>=120 && now-last_motion[1]>=120;
    if(imu_ok && wheels_still && s->accel_delta_g>0.12f && state!=CALIBRATING) {
        if(!disturbance_since || now-last_imu_check>80) disturbance_since=s->gyro_ms;
        last_imu_check=s->gyro_ms;
        last_disturbance=now;
        if(s->gyro_ms-disturbance_since>=80) lose_position();
    } else disturbance_since=0;
    if(state==CALIBRATING || !calibrated) {
        speed_cms=NAN;speed_since=0;speed_distance=0;
        update_north(s,now);return;
    }
    float angle=(dist[1]-dist[0])/TRACK_MM;
    if(state==TURN || state==ANGLE_TURN || state==SETTLING) {
        encoder_turn+=angle/DEG;
        if(fresh(now,s->gyro_ms,80) && dt>0 && dt<0.1f) gyro_turn+=s->gyro_dps*dt;
        else gyro_turn=NAN;
    }
    if(fresh(now,s->gyro_ms,80) && dt>0 && dt<0.1f && (moving() || dist[0] || dist[1]))
        angle=0.30f*angle+0.70f*s->gyro_dps*DEG*dt;
    else if(imu_ok && dt>0 && dt<0.1f && fabsf(s->gyro_dps)>0.8f)
        angle=s->gyro_dps*DEG*dt;
    float mid=yaw+angle*0.5f;
    float travel=(dist[0]+dist[1])*0.5f;
    if(!speed_since) speed_since=now;
    else speed_distance+=travel;
    uint32_t interval=now-speed_since;
    if(interval>=250) {
        speed_cms=100.f*speed_distance/interval; // mm/ms a cm/s
        speed_distance=0;
        speed_since=now;
    }
    if(state==ADVANCE && corner_tried) {
        corner_travel+=travel;
        if(corner_travel>=CORNER_CLEAR_MM) {corner_tried=0;corner_heading=0;corner_travel=0;}
    }
    x_mm+=travel*cosf(mid); y_mm+=travel*sinf(mid); yaw+=angle;
    update_north(s,now);
}
/**
 * @brief Consulta la distancia lateral y descarta muestras de más de 250 ms.
 * @param s Instantánea de sensores.
 * @param i Índice del ToF (0 izquierdo, 1 derecho).
 * @param now Tiempo actual en ms.
 * @return Distancia en milímetros o -1 si es inválida o antigua.
 */
static int side(const sensors_t *s,int i,uint32_t now) {
    return fresh(now,s->tof_ms[i],250)?s->tof_mm[i]:-1;
}
/** @brief Comprueba proximidad con una distancia válida, sin interpretar -1 como contacto. */
static bool near_side(int mm,int margin) {
    return mm>0 && mm<=SIDE_STOP_MM+margin;
}

/** @brief Selecciona un rumbo respecto a la entrada y comprueba la holgura antes del giro. */
static void choose_exit(const sensors_t *s,int left,int right,uint32_t now) {
    corner_tried|=1u<<corner_heading;
    // Laterales abiertos, laterales por verificar y, como último recurso, el regreso.
    static const int goals[]={1,3,1,3,2};
    static const char *const exits[]={"FRENTE","IZQUIERDA","REGRESO","DERECHA"};
    for(unsigned i=0;corner_heading!=2 && i<sizeof goals/sizeof goals[0];i++) {
        int goal=goals[i];
        if(corner_tried & (1u<<goal)) continue;
        int quarter=(goal-corner_heading+4)%4;
        int sign=quarter==3?-1:1;
        if(quarter==2) {
            sign=corner_heading==3?1:-1;
            if((sign>0 && near_side(left,SIDE_BRAKE_MARGIN_MM)) ||
               (sign<0 && near_side(right,SIDE_BRAKE_MARGIN_MM))) sign=-sign;
        }
        int mm=sign>0?left:right;
        if(near_side(mm,SIDE_BRAKE_MARGIN_MM)) continue;
        if(i<2 && (quarter==2 || mm<=STOP_MM)) continue;
        corner_tried|=1u<<goal;
        corner_heading=goal;
        int degrees=sign*(quarter==2?180:90);
        printf("ESQUINA salida=%s giro=%d izq=%d der=%d\n",exits[goal],degrees,left,right);
        start_turn(TURN,degrees,s,now);
        return;
    }
    enter(IDLE,now,"SIN_SALIDA_CONFIRMADA");
}
/** @brief Aumenta el PWM de avance según el espacio confirmado y el tiempo desde el arranque. */
static int forward_pwm(int front,int left,int right,uint32_t elapsed_ms) {
    if(left<=100 || right<=100 || front<=300) return DRIVE_PWM;
    float gain=fminf(1.f,(front-300)/300.f);
    gain=fminf(gain,(fminf(left,right)-100)/50.f);
    gain=fminf(gain,elapsed_ms/500.f);
    return DRIVE_PWM+(int)((CRUISE_PWM-DRIVE_PWM)*gain);
}
/**
 * @brief Actualiza los motores según el estado, las distancias y los tiempos de supervisión.
 * @param s Instantánea de sensores.
 * @param front Distancia frontal en mm, o -1 si falta un eco válido reciente.
 * @param ping_ms Instante del último eco en ms.
 * @param now Tiempo actual en ms.
 */
static void navigate(const sensors_t *s,int front,uint32_t ping_ms,uint32_t now) {
    int l=side(s,0,now),r=side(s,1,now);
    int ranges[2]={l,r};
    for(int i=0;i<2;i++) {
        if(near_side(ranges[i],0)) side_blocked[i]=true;
        else if(ranges[i]>SIDE_STOP_MM+SIDE_BRAKE_MARGIN_MM) side_blocked[i]=false;
    }
    if(state==MAG_CAPTURE && remote && !fresh(now,last_heartbeat(),LINK_TIMEOUT_MS))
        enter(IDLE,now,"ENLACE_PERDIDO");
    if(!moving()) return;
    unsigned blocked=(side_blocked[0]?1u:0u)|(side_blocked[1]?2u:0u);
    bool recovery=state==MANUAL && recovery_sides;
    if(recovery && now-entered>=350) {enter(IDLE,now,"FIN_DESPEJE");return;}
    bool allowed=recovery && !(blocked & ~recovery_sides) &&
        ((manual_left<0 && manual_right<0) ||
         (manual_left<0 && manual_right>0 && !(blocked&1u) && l>SIDE_STOP_MM+SIDE_BRAKE_MARGIN_MM) ||
         (manual_right<0 && manual_left>0 && !(blocked&2u) && r>SIDE_STOP_MM+SIDE_BRAKE_MARGIN_MM));
    if(blocked && !allowed) {
        const char *limit=side_blocked[0]?"LIMITE_IZQUIERDO":"LIMITE_DERECHO";
        enter(IDLE,now,side_blocked[0] && side_blocked[1]?"LIMITE_AMBOS":limit);return;
    }
    if(remote && !fresh(now,last_heartbeat(),LINK_TIMEOUT_MS)) {enter(IDLE,now,"ENLACE_PERDIDO");return;}
    bool close_left=near_side(l,SIDE_BRAKE_MARGIN_MM);
    bool close_right=near_side(r,SIDE_BRAKE_MARGIN_MM);
    if(state==ADVANCE && (close_left || close_right)) {
        enter(BRAKE,now,close_left?"BORDE_IZQUIERDO":"BORDE_DERECHO");return;
    }
    if(state==TURN) {
        int sign=trim_count?trim_sign:target_deg;
        if((sign>0 && close_left) || (sign<0 && close_right)) {
            enter(IDLE,now,"GIRO_SIN_HOLGURA");return;
        }
    }
    if(state==TURN || state==ANGLE_TURN || state==SETTLING) {
        if(!isfinite(gyro_turn) || !fresh(now,s->gyro_ms,80)) {
            enter(IDLE,now,"MPU_SIN_DATOS");return;
        }
        if(fabsf(s->gyro_dps)>2.f) last_rotation_ms=now;
    }
    if(state==SETTLING) {
        if(now-entered<400) return;
        // Esperar una lectura posterior al frenado y a la inmovilización de las ruedas.
        bool still=now-last_motion[0]>=200 && now-last_motion[1]>=200 && now-last_rotation_ms>=200;
        bool mag_ok=still && fresh(now,s->magnetic_ms,100);
        if((!still || (isfinite(initial_mag) && !mag_ok)) && now-entered<1200) return;
        if(cardinal_active) {
            if(!still) {enter(IDLE,now,"GIRO_SIN_REPOSO");return;}
            if(!mag_ok || s->mag_sample_ms!=s->magnetic_ms) {
                if(now-entered>=1200) enter(IDLE,now,"SIN_RUMBO_VALIDO");
                return;
            }
            float error=wrap(cardinal_goal*DEG-s->magnetic_deg*DEG-mount_offset)/DEG;
            if(fabsf(error)<=CARDINAL_TOLERANCE_DEG) enter(IDLE,now,"RUMBO_LISTO");
            else if(cardinal_corrections>=3) enter(IDLE,now,"RUMBO_FUERA_DE_MARGEN");
            else {
                cardinal_corrections++;
                start_turn(ANGLE_TURN,(int)lroundf(error),s,now);
            }
            return;
        }
        float error=target_deg-gyro_turn;
        if(still && fabsf(error)>TURN_TOLERANCE_DEG && trim_count<4) {
            trim_count++;
            trim_sign=error>0?1:-1;
            // Limita tanto el tiempo de tracción como el recorrido medido del pulso.
            trim_limit_ms=(uint32_t)fminf(100.f,15.f+5.f*fabsf(error));
            enter(turn_mode,now,"AJUSTE");
            return;
        }
        float mag=mag_ok?wrap((s->magnetic_deg-initial_mag)*DEG)/DEG:NAN;
        printf("GIRO_RESULTADO objetivo=%d mpu=%.1f encoders=%.1f qmc=%.1f fusion=%.1f grados\n",
               target_deg,gyro_turn,encoder_turn,mag,target_deg+(yaw-reference)/DEG);
        if(!isfinite(mag)) printf("QMC inicio=%s final=%s\n",
            isfinite(initial_mag)?"valido":"sin_rumbo_valido",
            !still?"en_movimiento":mag_ok?"valido":"sin_rumbo_valido");
        printf("GIRO_PRECISION error=%+.2f grados ajustes=%u\n",error,trim_count);
        if(!still) enter(IDLE,now,"GIRO_SIN_REPOSO");
        else if(fabsf(error)>TURN_TOLERANCE_DEG) enter(IDLE,now,"GIRO_FUERA_DE_MARGEN");
        else if(turn_mode==TURN) {
            reference=yaw;
            enter(WAIT_ECHO,now,"GIRO_COMPLETO");
        } else enter(IDLE,now,"FIN_GIRO");
        return;
    }
    if(state==WAIT_ECHO) {
        int measured=median_range(&front_window,front,ping_ms,now);
        if(measured<0 && now-entered<ECHO_RECOVERY_MS) return;
        if(measured>STOP_MM && !close_left && !close_right)
            enter(ADVANCE,now,"ECO_RECUPERADO");
        else enter(BRAKE,now,(close_left || close_right)?"BORDE_LATERAL":
                              measured<0?"SIN_ECO_VALIDO":"OBSTACULO");
        return;
    }
    if(state==BRAKE) {
        int left=median_range(&side_window[0],side(s,0,now),s->tof_ms[0],now);
        int right=median_range(&side_window[1],side(s,1,now),s->tof_ms[1],now);
        if(now-entered<180) return;
        if((left<0 || right<0) && now-entered<500) return;
        // Una muestra reciente próxima tiene prioridad sobre la mediana anterior.
        choose_exit(s,close_left?l:left,close_right?r:right,now);return;
    }
    if(now-last_motion[0]>650 || now-last_motion[1]>650) {enter(IDLE,now,"RUEDA_SIN_CUENTAS");return;}
    if(state==MANUAL) {
        if(manual_controller && now-web_seen>=2000) {enter(IDLE,now,"PANEL_SIN_ENLACE");return;}
        if(!manual_continuous && now-entered>=2000) {enter(IDLE,now,"FIN_MANIOBRA");return;}
        if(recovery) {
            int pwm=(manual_left==manual_right?DRIVE_PWM:TURN_PWM)*7/10;
            motor(manual_left<0?-pwm:pwm,manual_right<0?-pwm:pwm);return;
        }
        if(manual_left>0 && manual_right>0) {
            if(front<0) {enter(IDLE,now,"SIN_ECO_VALIDO");return;}
            if(front<=STOP_MM) {enter(IDLE,now,"OBSTACULO");return;}
            int pwm=forward_pwm(front,l,r,now-entered);
            pwm=pwm*power_percent/100;
            motor(pwm,pwm);return;
        }
        if(manual_left<0 && manual_right<0) motor(manual_left*power_percent/100,manual_right*power_percent/100);
        else motor(manual_left,manual_right);
        return;
    }
    if(state==TURN || state==ANGLE_TURN) {
        int sign=target_deg>0?1:-1;
        if(trim_count) {
            float remaining_deg=trim_sign*(target_deg-gyro_turn);
            if(remaining_deg<=0.5f || now-entered>=trim_limit_ms) {
                enter(SETTLING,now,"MEDICION");return;
            }
            int pwm=TURN_PWM*4/5;
            motor(-trim_sign*pwm,trim_sign*pwm);return;
        }
        float measured=sign*gyro_turn;
        float remaining=(abs(target_deg)-measured)*DEG;
        if(measured-progress_deg>=2.f) {
            progress_deg=measured;
            progress_ms=now;
        } else if(now-progress_ms>=700 && remaining>3*DEG) {
            lose_position();
            enter(IDLE,now,"GIRO_SIN_PROGRESO");
            printf("GIRO_ABORTADO objetivo=%d mpu=%.1f encoders=%.1f grados\n",
                   target_deg,gyro_turn,encoder_turn);
            return;
        }
        if(remaining<=3*DEG) {enter(SETTLING,now,"MEDICION");return;}
        uint32_t timeout=state==TURN && abs(target_deg)==90?4500:10000;
        if(now-entered>timeout) {enter(IDLE,now,"TIEMPO_GIRO");return;}
        int pwm=remaining<18*DEG?TURN_PWM*4/5:TURN_PWM;
        motor(-sign*pwm,sign*pwm); return;
    }
    if(front<0) {enter(WAIT_ECHO,now,"SIN_ECO_VALIDO");return;}
    if(front<=STOP_MM) {enter(WAIT_ECHO,now,"VERIFICAR_OBSTACULO");return;}
    int correction=(int)fmaxf(-30,fminf(30,85*wrap(reference-yaw)));
    int pwm=forward_pwm(front,l,r,now-entered)*power_percent/100;
    motor(pwm-correction,pwm+correction);
}
/**
 * @brief Difunde una trama EB1 y muestra una de cada diez por USB.
 * @param s Instantánea de sensores.
 * @param front Distancia frontal en mm, o -1 si es inválida.
 * @param ping_ms Instante del último eco en ms.
 * @param now Tiempo de emisión en ms.
 * @param seq Número de secuencia de la trama.
 */
static void telemetry(const sensors_t *s,int front,uint32_t ping_ms,uint32_t now,uint32_t seq) {
    char packet[246];
    bool env=fresh(now,s->env_ms,3000);
    // MPU, QMC, sonar, ToF izquierdo/derecho, BME, encoders izquierdo/derecho.
    char health[]="RRARRRNN";
    if(fresh(now,s->gyro_ms,80)) health[0]='G';
    if(fresh(now,s->mag_sample_ms,100))
        health[1]=s->magnetic_ms==s->mag_sample_ms?'G':'A';
    if(front>0) health[2]='G';
    for(int i=0;i<2;i++) {
        if(fresh(now,s->tof_ms[i],250) && s->tof_status[i]>=0)
            health[3+i]=s->tof_mm[i]>0?'G':'A';
        if(fresh(now,encoder_pulse_ms[i],650)) health[6+i]='G';
        else if(state==ADVANCE || state==ANGLE_TURN || state==TURN || state==MANUAL)
            health[6+i]='A';
    }
    if(env) health[5]='G';
    int len=snprintf(packet,sizeof packet,"EB1,%" PRIu32 ",%" PRIu32 ",%.1f,%.1f,%.2f,%d,%d,%d,%s,%s,%.2f,%.2f,%.2f,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%s",
        seq,now,aligned && calibrated && !xy_uncertain?x_mm:NAN,aligned && calibrated && !xy_uncertain?y_mm:NAN,aligned?wrap(yaw)/DEG:NAN,front,side(s,0,now),side(s,1,now),names[state],
        state==CALIBRATING?"MANUAL":reason,env?s->temp_c:NAN,env?s->humidity:NAN,env?s->pressure_hpa:NAN,
        SONAR_OFFSET_MM,front>0?ping_ms:0,env?s->env_ms:0,s->tof_ms[0],s->tof_ms[1],health);
    if(len>0 && len<(int)sizeof packet) transmit(packet,speed_cms,power_percent);
    if(state!=MAG_CAPTURE && seq%10==0) puts(packet);
}
/**
 * @brief Inicializa los subsistemas, recupera la calibración y ejecuta el control con un periodo nominal de 10 ms.
 */
void app_main(void) {
    ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_2,0));
    ESP_ERROR_CHECK(gpio_set_direction(GPIO_NUM_2,GPIO_MODE_OUTPUT));
    drive_init();
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(nvs_open("explora_final",NVS_READWRITE,&storage));
    size_t size=sizeof cpr;
    calibrated=nvs_get_blob(storage,"cpr",cpr,&size)==ESP_OK && size==sizeof cpr &&
               valid_cpr(cpr[0]) && valid_cpr(cpr[1]);
    size=sizeof mount_offset;
    if(nvs_get_blob(storage,"north_offset",&mount_offset,&size)!=ESP_OK ||
       size!=sizeof mount_offset || !isfinite(mount_offset) || fabsf(mount_offset)>3.142f) mount_offset=0;
    puts("ExploraBot: deja el chasis quieto 3 segundos. CAL CAL_MAG GUARDAR ESTADO NORTE ORIGEN INICIAR ALTO ADELANTE ATRAS IZQUIERDA DERECHA GIRO <grados>");
    mag_cal_t stored;
    size=sizeof stored;
    if(nvs_get_blob(storage,"mag_cal_v1",&stored,&size)==ESP_OK && size==sizeof stored &&
       valid_mag_cal(&stored)) sensors_set_mag_cal(&stored);
    sensors_start(); link_init();
    counts(previous);
    uint32_t before=now_ms(),seq=0,last_tx=0;
    uint32_t last_sample=0;
    TickType_t wake=xTaskGetTickCount();
    for(;;) {
        int32_t count[2]; counts(count);
        sensors_t sensors; sensors_snapshot(&sensors);
        int front; uint32_t stamp; sonar(&front,&stamp);
        uint32_t now=now_ms();
        if(!fresh(now,stamp,220)) front=-1;
        odometry(&sensors,count,(now-before)/1000.0f,now);before=now;
        command(next_command(),count,now,&sensors);
        update_north_led(&sensors,now);
        if(state==MAG_CAPTURE && sensors.mag_sample_ms!=last_sample) {
            last_sample=sensors.mag_sample_ms;
            const float *r=sensors.mag_raw, *c=sensors.mag_cal;
            if(remote) {
                char line[128];
                snprintf(line,sizeof line,"MAG,%" PRIu32 ",%.3f,%.3f,%.3f",last_sample,r[0],r[1],r[2]);
                radio_text(line);
            } else printf("%" PRIu32 ",%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f\n",
                   last_sample,r[0],r[1],r[2],c[0],c[1],c[2],
                   atan2f(-r[0],r[1])/DEG,atan2f(-c[0],c[1])/DEG);
        }
        navigate(&sensors,front,stamp,now);
        if(now-last_tx>=70) {
            if(seq%14==0) radio_text("ROBOTV " ROBOT_VERSION);
            telemetry(&sensors,front,stamp,now,seq++);
            if(state==CALIBRATING && seq%7==0) printf("Delta por 5 vueltas: %" PRId32 ",%" PRId32 "\n",count[0]-baseline[0],count[1]-baseline[1]);
            last_tx=now;
        }
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(10));
    }
}
