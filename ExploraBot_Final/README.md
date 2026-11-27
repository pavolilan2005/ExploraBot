# ExploraBot Final · Fase 1

Proyecto independiente para ESP32 DevKit V1 clásico, PlatformIO con ESP-IDF. Abre esta carpeta (la que contiene `platformio.ini`) como proyecto en VS Code. En PlatformIO selecciona **Build**, **Upload** y **Monitor** a 115200. Deja el chasis quieto mientras aparece el resumen de sensores. Los comandos son en mayúsculas y se envían con Enter.

## Control por Wi-Fi local

Con el firmware 1.0.7 cargado, conecta tu celular a la red **ExploraBot** con la clave **ExploraBot32**. Acepta permanecer en la red sin internet y abre **http://192.168.4.1/**. El monitor serie también imprime la dirección al arrancar.

**Iniciar recorrido** activa la navegación autónoma. **Alto** cancela el recorrido o la maniobra. Desde QUIETO puedes pulsar **Adelante**, **Atrás**, **Rotar izquierda** o **Rotar derecha** (hasta dos segundos), o pedir un cuarto de vuelta medido. El panel muestra el estado del firmware, el motivo, el rumbo y las distancias izquierda, frontal y derecha en milímetros. Cerrar la página deja que el recorrido autónomo continúe. Para detenerlo, pulsa **Alto** antes de salir.

La velocidad lineal del panel se estima con las CPR de ambas ruedas en intervalos de 250 ms, en cm/s y con signo negativo al retroceder. La potencia de marcha (70, 85 o 100 % del PWM calculado) se puede modificar en movimiento y vuelve a 100 % al reiniciar. Los dos botones continuos funcionan mientras la pestaña que dio la orden mantenga contacto; tras dos segundos sin recibir sus consultas el robot se detiene. Alto también cancela la maniobra. En reversa los ToF vigilan los laterales; el robot carece de sensor trasero. Los campos adicionales de velocidad y potencia se sirven solo al panel.

## Primera prueba · cinco vueltas por rueda

### Carga del binario ya compilado

Si vas a probar directamente la versión incluida, abre PowerShell en la carpeta del proyecto, cierra el monitor serial y sustituye COM5 por el puerto real. Ejecuta desde PowerShell:

```powershell
& "$env:USERPROFILE/.platformio/packages/tool-esptool/esptool.exe" --chip esp32 --port COM5 write-flash --flash-mode dio --flash-freq 40m --flash-size 4MB 0x1000 bin/bootloader.bin 0x8000 bin/partition-table.bin 0x10000 bin/explorabot_final.bin
```

Después abre el Monitor de PlatformIO a 115200. Los binarios corresponden a ESP-IDF 6.1.0, compilados con Espressif Clang para el ESP32 clásico. La orden escribe el bootloader, la tabla y la aplicación. El formato de calibración de esta versión se guarda en el espacio NVS `explora_final`.

### Calibración en el monitor

1. Eleva el chasis para que las ruedas puedan girar libremente y marca cada llanta. Envía `CAL`. El puente queda deshabilitado y ambos contadores de prueba empiezan en cero.
2. Gira **cada rueda cinco vueltas completas hacia adelante**. Puedes hacerlo una por una. Comprueba en el monitor que girar solo la izquierda modifica el primer conteo y girar solo la derecha modifica el segundo. Los deltas pueden tener signos opuestos.
3. Envía `GUARDAR`. Se imprime el total dividido entre cinco de cada rueda, con su signo. Las dos constantes se guardan juntas en NVS. Puedes consultar `ESTADO` después de reiniciar. Si pierdes la marca, repite `CAL` antes de guardar. `ALTO` cancela la prueba.
4. Comprueba la escala en piso con un recorrido recto marcado. La posición parte del centro del eje. Una vuelta completa de una llanta de 65 mm equivale aproximadamente a 204 mm. Para recalibrar, vuelve a ejecutar la prueba. Guardar reinicia el origen del mapa.

## Norte magnético y posición local

Al arrancar, deja el robot horizontal y quieto. Tras cinco muestras válidas y estables del QMC, el monitor imprime `NORTE ADQUIRIDO`. Hasta entonces, EB1 publica `nan` en X, Y y rumbo. El rumbo usa 0° al norte magnético, +90° al oeste y −90° al este. El mapa usa +X al norte y +Y al oeste, con origen en el punto de arranque. La posición física absoluta requiere una referencia externa.

El LED integrado de GPIO2 arranca apagado. Se enciende al adquirir la referencia con cinco muestras estables y permanece encendido en cualquier orientación mientras el QMC entregue un rumbo válido reciente. Una muestra rechazada o más de 100 ms sin rumbo válido apagan el LED. La odometría conserva la referencia adquirida y el LED vuelve a encenderse al recuperarse el QMC.

Por defecto, el frente usa el cero del QMC. Para ajustar una vez el montaje, apunta el frente al norte magnético usando una referencia externa, deja el chasis quieto y envía `NORTE` por USB. `NORTE GUARDADO` confirma que el desfase quedó en NVS para futuros arranques. Esta orden también reorienta las coordenadas locales ya acumuladas. Los giros solicitados siguen siendo relativos al rumbo de partida.

Con el MPU activo y las ruedas quietas, el giroscopio sigue los giros manuales sobre el plano. Si el acelerómetro detecta aceleración o inclinación sostenida respecto al reposo inicial (más de 0.12 g durante 80 ms con ruedas quietas), o un giro aborta por falta de progreso, se marca la posición como incierta. EB1 publica X,Y como `nan` y mantiene el rumbo por separado. Un traslado muy suave puede pasar inadvertido. Para recuperar el mismo mapa, vuelve a la marca física de origen y envía `ORIGEN` por USB o pulsa **Fijar aquí (0, 0)** en el panel. En otra marca se inicia un mapa con otro origen. Mantén el chasis horizontal al arrancar.

## Versionado del firmware

La revisión actual es **1.0.28**. Con cada modificación del firmware, incluidos los cambios de documentación en el código, incrementa la revisión una vez por conjunto de cambios y actualiza este número. En cada archivo propio de `src` que modifiques, escribe la nueva revisión en el campo `@version` del bloque Doxygen inicial. Así, cada archivo indica la última revisión en que cambió. La versión de los coeficientes del magnetómetro se lleva por separado.

Para generar la documentación de las interfaces y de las funciones internas, ejecuta `doxygen Doxyfile` desde la raíz del proyecto y abre `.pio/doxygen/html/index.html`.

## Calibración del QMC5883P por USB

1. Carga el firmware 1.0.3, deja el robot quieto durante el arranque y cierra el monitor de PlatformIO para liberar el puerto. Desde la raíz del proyecto ejecuta `python tools/calibrar_magnetometro.py COM5` con el puerto real. La aplicación usa NumPy, pyserial, PyQt5 y pyqtgraph.
2. La aplicación envía `CAL_MAG` al recibir telemetría. Desde `QUIETO`, el robot entra en captura con los motores deshabilitados. Cada línea USB contiene `t_ms,mx,my,mz,cx,cy,cz,rumbo_crudo,rumbo_cal`. Los campos XYZ están en µT y los rumbos en grados. La trama EB1 sigue por radio. También puedes iniciar la captura desde el monitor y terminarla con `ALTO`.
3. Pulsa **Capturar** y gira el robot completo en los tres ejes con el sensor montado en su posición definitiva. Reúne al menos 200 muestras con buena cobertura de XY, XZ e YZ. Pulsa **Elipsoide** y revisa la cobertura y la dispersión corregida antes de guardar.
4. **Guardar calibracion.h** crea una carpeta fechada dentro de `capturas` con el CSV y el encabezado. Los límites de campo son el mínimo y el máximo de la magnitud corregida observada, redondeados hacia afuera a décimas de µT. Revisa la captura por posibles interferencias antes de adoptar los valores.
5. Cierra el calibrador para enviar `ALTO` y liberar el puerto. Para aplicar un ajuste elegido, copia su encabezado a `src/calibracion.h`, actualiza su revisión según el versionado del proyecto, recompila y carga el nuevo firmware.

## Maniobras por USB

Desde QUIETO, con la calibración de ruedas guardada y el MPU activo, envía `GIRO 90` para girar a la izquierda o `GIRO -90` para girar a la derecha. Admite ángulos enteros de 5 a 180 grados en ambos sentidos. El comando GIRO controla el ángulo con el MPU. La odometría sigue combinando MPU (70 %) y encoders (30 %). Si el MPU deja de acumular al menos 2° en el sentido solicitado durante 700 ms, corta los motores con GIRO_SIN_PROGRESO. Después del reposo, FIN_GIRO requiere que el MPU esté a ±1° del objetivo, con ruedas y MPU en reposo durante al menos 200 ms. Si queda error, aplica hasta cuatro pulsos cortos hacia el objetivo y vuelve a medir después de cada uno. GIRO_PRECISION informa el error firmado (objetivo menos MPU) y los ajustes. Si se agotan, indica GIRO_FUERA_DE_MARGEN. Si no consigue reposo, indica GIRO_SIN_REPOSO. Reduce el PWM en los últimos 18 grados y corta la tracción al llegar a 3 grados del objetivo. La inercia puede producir error residual. Después del reposo, `GIRO_RESULTADO` informa el desplazamiento angular integrado por cada método y el giro fusionado. El QMC compara los rumbos inicial y final en el plano, módulo 360 grados; nan indica que falta una lectura válida. La línea QMC identifica si faltó al inicio o al final. Para este montaje el giro magnético es el rumbo final menos el inicial, normalizado a ±180 grados. ALTO interrumpe la prueba. El giro principal tiene un límite de 10 segundos. Cada ajuste agrega hasta 100 ms de tracción y hasta 1.2 s de espera para medir.


Con las ruedas levantadas, abre el monitor a 115200 y espera a que termine la inicialización. Desde `QUIETO`, escribe `ADELANTE`, `ATRAS`, `IZQUIERDA` o `DERECHA` y pulsa Enter. Cada orden dura hasta dos segundos. Los giros son sobre el eje del robot. Puedes enviar `ALTO` en cualquier momento. Espera a `QUIETO` antes de enviar la siguiente maniobra.

Puedes probar las maniobras antes de calibrar la odometría. Si alguna rueda deja de producir pulsos durante más de 650 ms, aparece `QUIETO RUEDA_SIN_CUENTAS`. Para probar `ADELANTE`, coloca una superficie frente al sonar a más de 20 cm y dentro de su alcance. Un eco inválido o un obstáculo a 20 cm o menos detiene el avance manual.

## Prueba del recorrido

- Coloca una caja plana de frente, inicialmente a más de 20 cm y dentro del alcance del ultrasónico. Comprueba que el valor frontal en la línea `EB1` disminuye al acercarla. Comprueba primero el mando `ALTO` con las ruedas levantadas.
- Envía `INICIAR`. La izquierda usa signo +1 y la derecha −1. En una arrancada USB, el cable debe poder acompañar el movimiento. El modo inalámbrico se inicia desde la base.
- INICIAR y ADELANTE elevan el PWM base de 94 a 145 sobre 255 según la distancia libre. El máximo requiere al menos 600 mm delante, 150 mm en ambos laterales y 500 ms de avance. Con 300 mm o menos delante, o 100 mm o menos en algún lateral, se usa el PWM de aproximación de 94. Una lectura lateral inválida también limita el avance a 94. Los límites de parada se comprueban antes de aplicar el PWM.
- En recorrido autónomo, ante un eco frontal inválido o de 200 mm o menos, frena y vuelve a medir. Usa la mediana de tres ecos distintos y recientes tomados después de parar. Una lectura corta aislada permite reanudar si la mediana supera 200 mm.
- Una lectura lateral válida de **60 mm o menos** detiene la maniobra. Desde QUIETO, una orden manual de Atrás permite un pulso de despeje de hasta 350 ms. Rotar izquierda/derecha permite el mismo pulso hacia el lado libre si mide más de 80 mm. Con ambos lados bloqueados solo se permite el retroceso. Comprueba el espacio trasero antes de pulsarlo. Cada ToF que activó el límite debe volver a medir **más de 80 mm**; una lectura inválida o antigua no lo libera. Una parada requiere otra orden de movimiento. En avance autónomo, la franja de 61 a 80 mm ya activa la evasión. Los dispositivos miden desde su montaje y el chasis puede seguir por inercia después del corte.
- En la esquina prefiere la izquierda si ambas salidas están abiertas. Comprueba cada rumbo con el sonar frontal después de girar. Si la primera salida falla antes de acumular 200 mm de avance estimado, busca la otra salida respecto a la orientación de entrada; esto puede requerir un giro de 180°. Si se agotan los laterales, prueba el rumbo de regreso (180° respecto a la entrada). Desde el lado izquierdo gira +90°; desde el derecho, −90°. Anuncia `ESQUINA salida=REGRESO`, verifica el eco frontal en reposo y avanza de frente si la mediana supera 200 mm y tiene holgura lateral. Si tampoco puede regresar, se detiene sin repetir el ciclo. La memoria se reinicia al acumular esos 200 mm o al iniciar otro recorrido.
- La odometría usa las dos ruedas. El ángulo combina giro diferencial y velocidad del MPU6050 cuando su lectura es reciente. El eje +X del mapa apunta al norte magnético, +Y al oeste y el giro antihorario es positivo. En los **sensores**, +Y apunta al frente y +X a la derecha. El QMC5883P aplica el ajuste de la captura de 5429 muestras del 24 de noviembre. Solo ajusta levemente el rumbo relativo en reposo, con campo y discrepancia angular aceptables.
- En la evasión de obstáculos, el robot frena y usa los ToF para elegir el lado del giro de 90°. Emplea el mismo control por MPU y hasta cuatro ajustes que el giro manual. Solo al confirmar ±1° en reposo entra en `ESPERA_ECO GIRO_COMPLETO`. Un fallo del MPU o un giro fuera de margen detienen el recorrido.
- Cada espera de ecos dura hasta dos segundos. ALTO interrumpe también la inspección. Los giros principales de 90° tienen hasta 4.5 s en evasión y los de inspección de 180° hasta 10 s.
- En `src/config.h` ajusta la separación entre centros de rueda (estimación inicial **197 mm**), el desplazamiento frontal del sonar (**81 mm**), el diámetro y los valores PWM de avance y giro. Verifica el giro real sobre una marca de 90° antes de grabar. La inercia, el agarre y la batería afectan al punto de detención.
- El BME680 toma una muestra ambiental aproximada por segundo y la telemetría la asocia con la posición actual. Muestra temperatura, humedad y presión en la estación durante la fase 2. El calentador de gas está desactivado.

## Conexiones

| Dispositivo | Señales |
|---|---|
| TB6612FNG | PWMA 25, AIN1 27, AIN2 14, PWMB 26, BIN1 13, BIN2 16, STBY 23 |
| Encoders | A/B izquierda 34/35 y derecha 32/33. Las señales deben entregar niveles lógicos de 3.3 V. Comprueba las resistencias de polarización del módulo si las salidas son de colector abierto. |
| HC-SR04 | TRIG 18, ECHO 19 con el divisor del esquema |
| I²C | SDA 21, SCL 22. Verifica los pull-up del bus a 3.3 V. |
| VL53L0X | XSHUT izquierdo 4, derecho 5, con pull-up en cada módulo. Arrancan separados y pasan de 0x29 a 0x30 y 0x31. Apuntan 45° hacia afuera. |
| MPU6050 / QMC5883P | MPU en 0x68 o 0x69. QMC en 0x2C. |
| BME680 manual | Módulo I²C a 3.3 V, GND común, SDA 21 y SCL 22. El firmware busca 0x76 y 0x77. Si el módulo expone CSB y SDO, configura CSB alto para I²C y fija SDO según la dirección deseada. |

## Inicio de la fase 2

1. Usa el segundo ESP32 como estación base. Configura ESP-NOW en el canal 1 y reenvía por USB a 115200 **todas** las tramas EB1 recibidas, una por línea. La consola USB del robot muestra solo una de cada diez.
2. Con la base conectada a la PC y su monitor serial cerrado, instala pyserial si hace falta (`python -m pip install pyserial`) y ejecuta `python tools/verificar_base.py COM4 --segundos 10`. Sustituye COM4 por el puerto de la **base**. La guía de entrega pide al menos 10 transmisiones/s; verifica también que la PC reciba 10 Hz o más con el robot en marcha. Revisa las pérdidas y que lleguen poses y ecos válidos para el mapa.
3. Para el programa de mapa, dibuja la trayectoria, la flecha de rumbo y un punto por eco frontal nuevo usando el contrato inferior. Omite poses no finitas, asocia cada eco con su pose temporal y compara la nube obtenida con dos o tres cajas de la pista.
4. Prueba `EB1 ALTO` desde la base mientras el robot avanza y comprueba el paro físico y `QUIETO,ALTO` en la PC. Verifica aparte el paro por pérdida de latido cuando el inicio fue por radio.

La validación en pista requiere la base y la PC conectadas. El verificador mide la recepción y libera el puerto al terminar; luego puede abrirlo el programa de mapa.

## Contrato para la estación de fase 2

ESP-NOW en interfaz STA, canal 1. El robot transmite por broadcast a intervalos nominales de 70 ms (aprox. 14 Hz), y refleja una trama de cada diez por USB. Compara el incremento de `seq` y la diferencia de `t_ms` en la estación para medir pérdidas y frecuencia real. Cada trama de radio es texto ASCII sin terminador NUL ni salto de línea.

```text
EB1,seq,t_ms,x_mm,y_mm,yaw_deg,frente_mm,izq_mm,der_mm,estado,motivo,temp_C,hum_pct,pres_hPa,offset_frente_mm,eco_ms,ambiente_ms,tof_izq_ms,tof_der_ms
```

Distancia inválida = −1. Ambiente inválido o antiguo = `nan`. En la PC, para un eco frontal válido, usa θ = yaw_deg × π/180 y proyecta el obstáculo a **(x + (offset + frente) cos θ, y + (offset + frente) sin θ)**. Dibuja los puntos frontales para la demostración. Los ToF orientan la decisión de giro; su proyección precisa requiere medir los desplazamientos de sus centros ópticos.

| Orden enviada al robot | Acción |
|---|---|
| `EB1 INICIAR` | Arranca en modo inalámbrico tras la calibración. La primera base que envía una orden de control queda asociada por MAC hasta reiniciar el robot. Enviar una vez por acción del usuario. |
| `EB1 LATIDO` | La base asociada lo repite cada 250 ms. Tras 1 s sin señal, el robot se detiene y espera otro inicio explícito. |
| `EB1 ALTO` | Orden prioritaria desde la base, aceptada también durante un giro. La estación puede repetirla y comprobar el estado QUIETO en la telemetría. |

Los tiempos `eco_ms` y `ambiente_ms` identifican la muestra original de cada sensor en el mismo reloj que `t_ms`. Cero indica dato inválido. En la PC, conserva una posición por tiempo y usa la más cercana al instante de adquisición para colocar cada nueva muestra, especialmente durante el giro.

El firmware de la estación con TFT y la aplicación de mapa están en [fase2](fase2/README.md), junto con las instrucciones de carga y las pruebas en pista.

## Controladores incluidos

- BME680 mediante Bosch BME68x SensorAPI, conservado con su licencia en `src/bosch`.
- VL53L0X basado en el controlador de Pololu y su secuencia de inicialización y calibración, con transporte I²C adaptado a ESP-IDF. Licencia en `src/pololu`.
- La configuración del QMC y los criterios de fusión parten de las referencias del docente. Los coeficientes magnéticos proceden de la captura `20261124_235711_748926` y deben comprobarse con el sensor en su posición final.

Con el robot quieto, envía `ESTADO` por el USB del robot para ver por lado la distancia bruta, el estado interno (11 aceptado, -1 error al leer el bloque), la distancia usada y la edad. Mueve un cartón plano a 200, 400 y 600 mm del centro óptico sobre la dirección del haz de cada sensor.
