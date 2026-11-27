# Estación terrena de ExploraBot · Fase 2

El proyecto PlatformIO de la estación está en `fase2/base`. El proyecto de la carpeta principal corresponde al robot. La aplicación de PC está en `fase2/mapa.py`. El robot con la versión 1.0.23 ya transmite las tramas necesarias.

## Cargar la base

Conecta únicamente la estación terrena por USB, identifica su puerto y cierra cualquier monitor que lo esté usando. En VS Code abre la carpeta **fase2/base**, selecciona el entorno **base** y pulsa **Upload**. También puedes cargar los tres archivos compilados desde PowerShell en la raíz de ExploraBot_Final. Cambia COM4 por el puerto de la estación.

```powershell
& "$env:USERPROFILE/.platformio/packages/tool-esptool/esptool.exe" --chip esp32 --port COM4 write-flash --flash-mode dio --flash-freq 40m --flash-size 4MB 0x1000 fase2/bin/bootloader.bin 0x8000 fase2/bin/partition-table.bin 0x10000 fase2/bin/estacion_terrena.bin
```

## Pantalla y LED

La base escucha ESP-NOW en el canal 1 y selecciona el primer emisor de tramas EB1. Para cambiar de robot, apaga el anterior y reinicia la base. La ST7789 muestra estado, motivo, rumbo magnético, frente, izquierda, derecha y coordenadas. Una medida ausente aparece como dos guiones. La TFT se actualiza cuatro veces por segundo en su propia tarea. El puente USB reenvía cada trama recibida, independientemente del refresco de la pantalla.

| Indicador | Comportamiento |
|---|---|
| Blanco | Alimentación de 3.3 V, conectado directamente en la PCB |
| Azul, GPIO21 (MISSING) | Parpadea cada medio segundo al buscar al robot. Con enlace, queda fijo durante un límite izquierdo, derecho o de ambos lados. |
| Verde, GPIO22 (OK) | Encendido mientras llega telemetría reciente, incluso durante un aviso. |
| Rojo, GPIO25 (WARNING) | ALTO, espera por eco inválido y paros por fallo reportados por el robot, como MPU_SIN_DATOS. |

Cableado de la ST7789 en SPI2 a 20 MHz: SCK 18, MOSI 23, MISO 19, CS 15, DC 2, RST 4 y luz 27. El SX127x comparte el bus y queda deseleccionado con NSS (GPIO5) alto. La orientación y la fuente de la pantalla proceden del [firmware de esta PCB](https://github.com/pavolilan2005/EstacionTerrena/blob/9abeff264f7d01a2e26987e8d87aa4d8f8484c44/Firmware_EstacionTerrena/main/display.c).

## Mapa en la PC

Desde PowerShell, en la raíz de ExploraBot_Final, instala las dependencias y abre la demostración.

```powershell
python -m pip install pyserial matplotlib
python fase2/mapa.py --demo
```

Para recibir el robot, enciéndelo horizontal y quieto hasta que adquiera norte. Colócalo en la marca de salida y fija el origen con el panel del robot. Cierra la demostración y el monitor serie de la base. Ejecuta el verificador y, al terminar, abre el mapa.

```powershell
python tools/verificar_base.py COM4 --segundos 10
python fase2/mapa.py COM4
```

El norte queda arriba y el este a la derecha. La línea azul sigue el centro del eje, la flecha indica el rumbo, los puntos coral representan los ecos frontales, los verdes el ToF izquierdo y los morados el derecho. La posición se estima por odometría. Si el robot declara posición incierta, el mapa interrumpe el trazo. Si fijas un origen físico diferente, vuelve a abrir el mapa para iniciar otro recorrido.

**INICIAR** solicita el recorrido por radio. La aplicación envía latidos mientras conserva la sesión. **ALTO** cancela el movimiento. Comprueba el resultado en el estado recibido. Si cierras el mapa durante el recorrido, solicita ALTO. Si se pierde la conexión, la estación deja de transmitir latidos y el robot iniciado por radio aplica su temporizador de paro. La comprobación de pérdida de enlace debe empezar con INICIAR en el mapa.

## Comprobación en pista

1. Enciende la base sola y comprueba que aparecen el azul y SIN ENLACE. Enciende el robot y compara los valores de la TFT con el panel web.
2. Comprueba con el verificador una recepción de al menos 10 Hz durante diez segundos, con poses y ecos válidos. Repite en movimiento.
3. Coloca dos o tres cajas de cara plana en posiciones medidas. Con el origen marcado, recorre la pista y compara los puntos del mapa con las caras de las cajas.
4. Durante un avance iniciado desde el mapa, pulsa ALTO. Comprueba el paro físico y QUIETO / ALTO. Inicia otro recorrido y desconecta la base para comprobar el paro físico por pérdida de latido. Reconecta y comprueba que se necesita otro inicio.

El robot 1.0.25 transmite 19 campos EB1. Los dos últimos son los tiempos de lectura de los ToF izquierdo y derecho en el reloj del robot. Actualiza primero la base a 1.0.2 (acepta 17 y 19 campos), después el robot y finalmente abre el mapa nuevo. Con un robot anterior se conserva el filtro de giro aproximado.

El perfil lateral usa un presupuesto de 33 ms, con medición cada 60 ms. El mapa proyecta una vez cada muestra válida, con posición y rumbo interpolados al centro aproximado de la medición. Acepta de 38 a 2000 mm a la izquierda y de 48 a 2000 mm a la derecha. Un retorno ausente queda sin punto. El HC-SR04 conserva su propio alcance y sello temporal. Para ajustar la geometría, introduce en MONTAJE_TOF de fase2/mapa.py el avance y desplazamiento hacia la izquierda del centro óptico de cada sensor respecto al centro del eje, en mm, y su ángulo real. Los valores iniciales son cero para ambos desplazamientos y ±45° para los ángulos. Para comprobar la precisión física, mide desde el centro óptico hasta una superficie plana perpendicular al haz, por ejemplo a 0.5, 1 y 2 m, bajo la iluminación de la pista.

El envío de latidos y la recepción USB se ejecutan en un hilo separado del dibujo. Encuadrar pista centra la vista en la trayectoria con 350 mm de margen. Desactívalo para ver todos los puntos. Guardar mapa exporta la vista actual como PNG.

## Control y seguimiento

Usa la estación 1.0.4 y el robot 1.0.28 para controlar por USB/ESP-NOW desde la pestaña Movimiento. Potencia se puede cambiar en marcha. ALTO queda disponible desde ambos paneles. Las maniobras por radio dependen del latido de la PC y conservan los límites del robot. Los controles web siguen en la red local del robot.

Seguir robot mantiene la posición actual en el centro con el norte magnético arriba. La rosa de los vientos mantiene fijos los ocho puntos cardinales. Su aguja indica hacia dónde mira el chasis, con azimut magnético de 0° al norte, 90° al este, 180° al sur y 270° al oeste. Encuadrar pista muestra el recorrido completo. El filtro de puntos atravesados usa 70 mm a cada lado del centro del eje.

ALTO frena inmediatamente. Durante dos segundos se publica ALTO / PAUSA. Después el robot publica QUIETO / LISTO y acepta una orden nueva desde el mapa, la web o USB. La alerta roja de la base sigue la pausa real del robot.

## Calibrar el magnetómetro con el robot en batería

La TFT y la cabecera del panel web muestran las versiones anunciadas por ambos equipos. Para esta función instala ExploraBot 1.0.29 y estación 1.0.5. Con el robot quieto, cierra el mapeador o monitor que tenga abierto el puerto de la base. Ejecuta desde la raíz del proyecto:

```powershell
python tools/calibrar_magnetometro.py COM5 --base
```

Pulsa **Capturar**, gira e inclina el chasis en los tres ejes y calcula **Elipsoide**. Revisa la cobertura y la dispersión. Con **Aplicar al robot**, el robot guarda el ajuste en NVS y responde con la confirmación. **Guardar calibracion.h** conserva una copia en la PC. El ajuste en NVS tiene prioridad sobre el encabezado compilado y se recupera al encender. Al terminar, apoya el chasis, cierra el calibrador y espera a que el robot adquiera norte en reposo.
