# 🏠Smart Home & IoT Automation | ESP32 + Web Control

Este es mi proyecto final de la secundaria técnica. Es un sistema integral de automatización que gestiona múltiples periféricos y sensores, permitiendo el control tanto automatizado como manual mediante una interfaz web personalizada.

## Funcionalidades del Sistema
*   **Gestión de Clima:** Monitoreo de temperatura y humedad con sensor **DHT11**, con activación automática de un mini-cooler según umbrales preconfigurados.
*   **Seguridad e Iluminación:** Detección de movimiento con sensor PIR para el encendido de luminarias y notificación en tiempo real vía web.
*   **Sistema de Riego Inteligente:** Uso de sensor de humedad de suelo (**Capacitive Soil Moisture**) para el accionamiento de una minibomba de agua.
*   **Control Lumínico:** Fotosensor para el encendido automático de luces LED según la luz ambiental.
*   **Modo Dual:** Interfaz web que permite conmutar entre control **Manual** (accionamiento directo de actuadores) y **Automático** (lógica basada en sensores).

## Stack Tecnológico
*   **Hardware:** ESP32, C++ (Arduino Framework).
*   **Web Frontend:** HTML5, CSS3 y JavaScript "Vanilla" (sin frameworks, para profundizar en las bases del DOM).
*   **Desarrollo asistido:** Implementación de **IA** para el refactoring de funciones de conectividad Wi-Fi y optimización de la estructura del código.

## Desafíos Técnicos Superados
El principal reto fue la latencia en la actualización de datos en la web. Investigué e implementé el envío de información de forma asincrónica mediante paquetes **JSON**. Fue mi primer contacto con problemas de concurrencia y optimización de tráfico de red, logrando una interfaz fluida y eficiente.

-------
**Nahuel Montes**  
Estudiante de Ingeniería (UBA) | Técnico en Informática
