# 🎛️ ProyectosUnidad3_Esp32

Repositorio con las prácticas avanzadas de control continuo en lazo cerrado (algoritmos Proporcional y PID discreto con compensación *anti-windup*), regulación de potencia mediante dimmer mecánico motorizado e interfaces hombre-máquina (LCD I2C y pantallas táctiles HMI Nextion) desarrolladas con **ESP32**. Dentro de la carpeta de cada práctica se adjuntan los 📄 **documentos de reporte**, el 💻 **código fuente en uso** y el 🔌 **diagrama de conexiones** correspondiente.

## 📂 Contenido del repositorio

- 🎛️ **proyecto 8:** Controlador Proporcional (P) de temperatura en lazo cerrado con sensor digital DS18B20, configuración de *setpoint* (`T_ref`) y ganancia `Kp` mediante teclado matricial 4x4, pantalla LCD I2C 16x2 con doble vista y regulación de potencia térmica accionando un dimmer de CA con un servomotor calibrado ($90^\circ$ a $180^\circ$).
- 📈 **proyecto 9:** Controlador PID discreto de temperatura con *anti-windup clamping* y derivada sobre la medición, sintonización en vivo (`T_ref`, `Kp`, `Ki`, `Kd`) por teclado matricial 4x4, pantalla LCD I2C 16x2 con alternancia automática de diagnóstico y accionamiento de dimmer de CA mediante servomotor ($80^\circ$ a $180^\circ$).
- 🖥️ **proyecto 10:** Controlador PID discreto de temperatura con interfaz táctil **HMI Nextion** vía comunicación serial UART (`Serial2`), sintonización remota mediante tramas de configuración (`CFG:Kp,Ki,Kd,SP`), graficación en tiempo real en componente *Waveform* (temperatura actual vs. *setpoint*) y control de dimmer de CA por servomotor.
