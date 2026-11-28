# 🖥️ Práctica 10: Controlador PID Discreto de Temperatura con Interfaz HMI Nextion (ESP32)

Sistema de control continuo de temperatura en lazo cerrado basado en un algoritmo **PID discreto** con compensación *anti-windup* condicional y derivada sobre la medición, implementado en el microcontrolador **ESP32** e integrado con una pantalla táctil industrial **HMI Nextion**. Mide la temperatura del proceso con un sensor digital **DS18B20**, recibe parámetros de sintonización remota (`Kp`, `Ki`, `Kd`, `SP`) desde la interfaz táctil vía comunicación serial UART (`Serial2`), envía datos numéricos y curvas de tendencia en tiempo real hacia un componente gráfico *Waveform* y regula la potencia térmica de un foco incandescente posicionando un **dimmer de CA** mediante un **servomotor** calibrado.

---

## 📚 Librerías Necesarias

- **`Arduino.h` y `HardwareSerial.h`**: Librerías nativas incluidas en el paquete base del ESP32 para funciones generales y gestión del puerto serie por hardware (`Serial2`).
- **`OneWire.h`**: Librería externa para gestionar el protocolo de comunicación de un solo hilo (*1-Wire*) del sensor DS18B20 (autor: Paul Stoffregen).
- **`DallasTemperature.h`**: Librería externa que gestiona la lectura en grados Celsius y la conversión no bloqueante del sensor DS18B20 (autor: Miles Burton).
- **`ESP32Servo.h`**: Librería externa para generar señales PWM precisas mediante los temporizadores de hardware del ESP32 (autor: Kevin Harrington / John K. Bennett).

*(Nota: No requiere librerías externas para la pantalla Nextion, ya que el protocolo serial con terminación de trama `0xFF 0xFF 0xFF` se gestiona de forma nativa y ligera mediante `Serial2`).*

---

## 🧰 Componentes, Sensores y Actuadores Utilizados

- **Microcontrolador:** ESP32 (DevKit V1 de 30 pines).
- **Sensor de temperatura:** 1x Sensor digital **DS18B20** (encapsulado TO-92 o sonda impermeable) + 1x Resistencia *pull-up* de $4.7\,\text{k}\Omega$.
- **Interfaz Hombre-Máquina (HMI):** 1x Pantalla táctil **Nextion HMI** (serie NX / Discovery / Enhanced, configurada a `9600 baudios`) con interfaz gráfica cargada (`.tft`).
- **Actuador electromecánico y etapa de potencia:**
  - 1x Servomotor estándar o micro-servo (ej. `SG90` o `MG996R`) con acople mecánico aislante al eje del dimmer.
  - 1x Módulo **Dimmer rotativo de CA** (basado en TRIAC) para regulación de potencia.
  - 1x Foco incandescente (carga resistiva dimmeable en CA) con socket y clavija.
- **Alimentación:** Fuente externa regulada de **5 V CC** (mínimo $1.5\,\text{A}$ – $2\,\text{A}$) para alimentar de forma estable el servomotor y la pantalla Nextion (con `GND` común al ESP32), más alimentación de red (110 V / 220 V CA) para el circuito del dimmer.

---

## 🔌 Tabla de Conexiones (Pinout)

| Componente | Pin ESP32 | Modo / Bus | Conexión física y observaciones |
| :--- | :--- | :--- | :--- |
| **DS18B20 (`DATA`)** | `GPIO 4` | `1-Wire` | Pin central (`DATA`) al `GPIO 4` con resistencia de **$4.7\,\text{k}\Omega$** hacia `3.3V`. |
| **Servomotor (`Señal`)** | `GPIO 18` | `PWM (50 Hz)` | Cable de señal al `GPIO 18`; `VCC` a fuente externa de `5V` y `GND` a tierra común. |
| **Nextion HMI (`TX` amarillo)** | `GPIO 26` | `UART2 RX` (`RXD2`) | Línea de transmisión de la pantalla Nextion hacia recepción del ESP32. |
| **Nextion HMI (`RX` azul)** | `GPIO 27` | `UART2 TX` (`TXD2`) | Línea de recepción de la pantalla Nextion desde transmisión del ESP32. |
| **Alimentación Nextion (`+5V / GND`)** | `VIN / GND` | Alimentación `5V` | Conectar `5V` de fuente externa y unir `GND` con el ESP32. |

---

## ⚙️ Funcionamiento, Algoritmo PID y Protocolo HMI

1. **Comunicación bidireccional con HMI Nextion (`9600 baudios`):**
   - **Recepción de parámetros desde Nextion (`CFG:`):** El bucle principal escucha continuamente el puerto `Serial2`. Cuando el usuario presiona el botón de envío en la pantalla táctil, el ESP32 decodifica la trama `CFG:Kp,Ki,Kd,SP\n` y actualiza en vivo las ganancias y el *setpoint* (`Kp = 4.0`, `Ki = 0.3`, `Kd = 1.0`, `SP = 35.0` por defecto).
   - **Envío de telemetría y graficación (`actualizarNextion()`):** Cada segundo envía comandos terminados con tres bytes `0xFF` para refrescar los campos de texto (`tPV.txt`, `tSP.txt`, `tErr.txt`, `tOut.txt`) y alimentar dos canales del componente gráfico **Waveform (`ID 5`)**, escalando el rango térmico de $0\,^\circ\text{C}$ a $75\,^\circ\text{C}$ al rango vertical interno de $0$ a $255$:
     - **Canal 0 (Azul):** Temperatura actual del proceso (`PV`).
     - **Canal 1 (Rojo):** Temperatura deseada o *Setpoint* (`SP`).
2. **Algoritmo PID Discreto con *Anti-Windup* Condicional (`Ts = 1.0 s`):**
   - Calcula el error $e(t) = SP - PV$ y la derivada directamente sobre la medición $dPV/dt = (PV - PV_{\text{ant}})/dt$ para eliminar saltos bruscos (*Derivative Kick*) al cambiar el *setpoint*.
   - Evalúa la salida cruda $u_{\text{raw}} = K_p \cdot e(t) + K_i \cdot \int e(t)\,dt - K_d \cdot \frac{dPV}{dt}$ y aplica saturación entre $0\%$ y $100\%$. Si el actuador satura, el término integral **solo continúa acumulando cuando el signo del error tiende a sacar al sistema de la saturación** (*anti-windup* condicional).
3. **Posicionamiento del Dimmer Mecánico:** El servomotor inicia en `50°` (zona muerta / apagado) durante los `2000 ms` de arranque de la pantalla Nextion y, una vez activo el lazo, mapea linealmente la salida $Out \in [0\%, 100\%]$ al rango operativo de **`90°` a `180°`**.

---

## 🛡️ Cuidados de Sensores, Actuadores y Precauciones Eléctricas

- **Aislamiento galvánico y seguridad con Corriente Alterna (110 V / 220 V CA):** El dimmer regula voltaje de red eléctrico potencialmente mortal. Utiliza un **acople mecánico aislante** (plástico, nylon o pieza impresa en 3D) entre la cruceta del servomotor y el vástago del potenciómetro del dimmer para evitar cualquier contacto eléctrico hacia el servo, el ESP32 o la pantalla táctil. Aísla todas las terminales de CA con cinta aislante o termofit.
- **Alimentación dedicada de 5 V para Nextion y Servomotor:** Tanto la pantalla Nextion (especialmente con el brillo al máximo) como el servomotor demandan picos de corriente elevados. Aliméntalos mediante una **fuente externa regulada de 5 V CC (mínimo 2 A)** uniendo su terminal negativo (`GND`) con el `GND` del ESP32 para evitar parpadeos en la interfaz táctil o reinicios del microcontrolador.
- **Compatibilidad lógica UART (`3.3 V` vs `5 V`):** La pantalla Nextion se alimenta a `5 V`, pero sus líneas de comunicación `TX` y `RX` operan a niveles lógicos TTL de **`3.3 V`**, por lo que son directamente compatibles con los pines `GPIO 26` y `GPIO 27` del ESP32 sin requerir conversores de nivel. Verifica que los cables `TX` y `RX` estén cruzados (`TX` Nextion $\rightarrow$ `GPIO 26`, `RX` Nextion $\rightarrow$ `GPIO 27`).
- **Compatibilidad de la carga en el Dimmer:** Utiliza exclusivamente un **foco incandescente o halógeno** (carga resistiva). Los focos LED estándar no dimmeables parpadean erráticamente, no responden de forma lineal al ángulo de disparo y pueden dañar el TRIAC del dimmer.
- **Calibración de topes mecánicos (`50°` / `90°` a `180°`):** Antes de fijar el acople mecánico al potenciómetro del dimmer, verifica que el recorrido del servomotor entre `50°` (reposo inicial) y `180°` (potencia máxima) no choque contra los topes físicos internos del potenciómetro; de lo contrario, el servo entrará en corriente de rotor bloqueado (*stall current*), sobrecalentándose y dañando sus engranes.
- **Resistencia *pull-up* y polaridad del DS18B20:** Coloca obligatoriamente la resistencia de **$4.7\,\text{k}\Omega$** entre `DATA` (`GPIO 4`) y `3.3V` para evitar que el sensor devuelva `DEVICE_DISCONNECTED_C` (`-127 °C`), y verifica la orientación de sus pines (`GND`, `DATA`, `VDD`) antes de energizar el circuito.
