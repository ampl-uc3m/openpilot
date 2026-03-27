# Autoware Universe Bridge for Openpilot (Hyundai Ioniq 5)

Este proyecto implementa una pasarela de comunicación de grado de ingeniería entre el ecosistema **Autoware Universe** y el núcleo de mensajería de **Openpilot**. Está diseñado específicamente para el **Hyundai Ioniq 5 2022**, utilizando modelos de física avanzada y protocolos de red de alta velocidad.

---

## 1. Arquitectura de la Solución (Los 4 Pilares)

La integración se divide en cuatro componentes especializados localizados en `openpilot/tools/autoware/`:

1.  **`openpilot_sim.py` (Digital Twin)**: Simulador de física avanzada basado en el modelo `DELAY_STEER_ACC_GEARED`. Replica la inercia, los retrasos de red y la cinemática de Ackermann del Ioniq 5.
2.  **`autowared.py` (Actuation Interface)**: El "músculo" del sistema. Procesa los comandos JSON de Autoware y los traduce en señales de bajo nivel para el bus `carControl` de Openpilot. 
    *   **Lógica de Prioridades**: Implementa un selector inteligente. Si detecta comandos en el bloque `actuation` (pedales directos), ignora el comando cinemático para permitir un control de "bajo nivel" total.
    *   **Control de Dirección**: Realiza la conversión de radianes de rueda a grados de volante utilizando el `steering_ratio` real del Ioniq 5.
    *   **Seguridad Longitudinal**: Si Autoware no define una aceleración, el script calcula automáticamente una rampa de aceleración/frenado suave basada en el error de velocidad (Controlador Proporcional).
3.  **`autoware_feedback.py` (State Reporter)**: Transforma la telemetría del bus CAN de Openpilot en reportes estandarizados de Autoware (Velocity, Steering, Gear, Turn Indicators).
4.  **`mock_autoware.py` (Validation Tool)**: Emula el comportamiento del planificador de Autoware para pruebas de lazo cerrado y monitorización en tiempo real.

---

## 2. Configuración del Vehículo (`vehicle_params.json`)

Se utiliza un archivo de configuración centralizado con parámetros reales de ingeniería extraídos de la base de datos de Openpilot para el **Hyundai Ioniq 5 2022 (Plataforma E-GMP)**:

*   **Wheelbase**: 2.97 m.
*   **Steering Ratio**: 14.26 (Relación real para evitar oscilaciones).
*   **Física de Actuadores**:
    *   Retraso de aceleración: 0.12s.
    *   Retraso de dirección: 0.10s.
    *   Límite de giro (Steer Rate): 4.0 rad/s.

---

## 3. Preparación del Entorno y Compilación

### Requisitos del Sistema
Es necesario instalar las dependencias de compilación, el núcleo de serialización Cap'n Proto y las librerías de desarrollo de ZMQ:
```bash
sudo apt-get update
sudo apt-get install -y scons build-essential libcapnp-dev clang libzmq3-dev
```

### Configuración del Repositorio
1.  **Clonación y Submódulos**:
    ```bash
    git clone --recurse-submodules https://github.com/ampl-uc3m/openpilot.git
    cd openpilot
    git submodule update --init --recursive
    ```
2.  **Configuración de Dependencias**:
    Ejecutar el script oficial para librerías de sistema:
    ```bash
    bash tools/ubuntu_setup.sh
    ```
3.  **Correcciones Críticas (Manual Fixes)**:
    *   Actualizar `uv.lock` para resolver discrepancias de hash en `MetaDrive`.
    *   Registrar librerías faltantes en el entorno virtual:
        ```bash
        uv add aenum tomli
        ```

### Compilación del Núcleo (`cereal`)
Para que los scripts hablen el lenguaje nativo del vehículo, es imprescindible compilar el sistema de mensajería:
```bash
uv run scons -j$(nproc) cereal/
```
*Esto genera los binarios `.so` necesarios para que Python importe `cereal.messaging`.*

---

## 4. Ejecución del Sistema

Para lanzar el entorno completo de simulación e integración con un solo comando:

```bash
# Ejecutar desde la raíz de openpilot
uv run tools/autoware/run_autoware_integration.sh
```

El script configurará automáticamente el `PYTHONPATH` y lanzará los cuatro servicios en red ZMQ sincronizada. Para finalizar la simulación, presione `Ctrl + C`.

---

## 5. Monitorización en Tiempo Real

Al ejecutar el sistema, verás el **Monitor de Estado** del Mock de Autoware. Este representa la "visión" que Autoware tiene del vehículo:

### Ejemplo de Salida:
```text
--- MOCK AUTOWARE: MONITOR DE VEHÍCULO ---
VELOCIDAD:  2.95 m/s | Yaw:  0.15 rad/s
DIRECCIÓN:  0.15 rad (Rueda)
MARCHA: 1 (2=DRIVE, 20=REV, 22=PARK)
LUCES: 1 (2=LEFT, 3=RIGHT)
PEDALES: Gas 0.00 | Freno 0.00
TIMESTAMP: 1770117338.8852935
```

### Análisis Técnico de los Datos:
1.  **VELOCIDAD (2.95 m/s)**: El vehículo se desplaza a ~10.6 km/h. Confirma que la física longitudinal está respondiendo a los comandos de aceleración.
2.  **Yaw (0.15 rad/s)**: Velocidad de rotación calculada mediante el modelo de bicicleta cinemática basado en el wheelbase de 2.97m.
3.  **DIRECCIÓN (0.15 rad)**: Ángulo real de las ruedas delanteras. La transición suave de este valor confirma que las constantes de tiempo del actuador de dirección están activas.
4.  **MARCHA (1)**: Indica el estado de la transmisión según el estándar Autoware (1=Neutral/Park). El simulador utiliza este valor para bloquear o permitir el movimiento.
5.  **TIMESTAMP**: Tiempo Unix de alta precisión que garantiza la sincronización necesaria para los algoritmos de localización (EKF) de Autoware.

---

## 6. Detalles de Implementación: `autowared.py`

Este componente actúa como el traductor de comandos entre Autoware y el bus CAN del vehículo. Su lógica interna garantiza una transición segura entre diferentes modos de control:

*   **Ingesta de Datos**: Utiliza un socket `ZMQ.SUB` para capturar el JSON consolidado de Autoware.
*   **Gestión de Prioridades**:
    *   **Modo Raw Actuation**: Si el JSON contiene valores en el bloque `actuation` (`accel_cmd` o `brake_cmd` > 0), el script entra en modo de actuación directa. Los valores se escalan (Aceleración x2.0, Freno x-4.0) para proporcionar una respuesta de frenado más agresiva por seguridad.
    *   **Modo Kinematic Control**: Si el bloque `actuation` está vacío, obedece al bloque `control`. Utiliza el campo `is_defined_acceleration` para decidir si inyectar la aceleración del planificador o calcular una propia basada en el error de velocidad.
*   **Interfaz Openpilot**: Publica el mensaje `carControl` a 100Hz. Este mensaje es el estándar que el proceso `boardd` de Openpilot utiliza para enviar tramas al Panda y, finalmente, al vehículo.
*   **Failsafe**: Si el script detecta que `selfdriveState.enabled` es falso o no recibe comandos de Autoware, inyecta automáticamente una deceleración de `-2.0 m/s²` y pone el sistema en estado `stopping`.

---

## 7. Detalles de Implementación: `autoware_feedback.py`

Este script es el encargado de cerrar el lazo de control, informando a Autoware sobre el estado real del vehículo (Ground Truth) extraído del bus CAN.

*   **Suscripción de Telemetría**: Escucha el mensaje `carState` de Openpilot a 100Hz.
*   **Normalización de Unidades**:
    *   **Ángulo de Dirección**: Realiza la conversión inversa de la desmultiplicación del vehículo. Toma los grados del volante (`steeringAngleDeg`) y los transforma en radianes de rueda (`steering_tire_angle`) usando el `steering_ratio` real del Ioniq 5.
    *   **Velocidad y Guiñada**: Mapea `vEgo` y `yawRate` directamente, asegurando que el filtro de Kalman (EKF) de Autoware reciba datos físicos coherentes.
*   **Mapeo de Transmisión (Cap'n Proto Compatibility)**: Gestiona la complejidad de los objetos `DynamicEnum` de la versión compilada de openpilot. Traduce dinámicamente los estados internos (`drive`, `reverse`, `park`, `neutral`) a los códigos numéricos estándar de Autoware (2, 20, 22, 1).
*   **Detección de Intervención (Driver Override)**: Una característica crítica de seguridad. El reporte incluye el bloque `driver_intervention`, que monitorea si el conductor humano está aplicando presión manual sobre el volante o los pedales (`steering_pressed`, `gas_pressed`, `brake_pressed`), permitiendo que Autoware decida si debe ceder el control.

---

## 8. Detalles de Implementación: `openpilot_sim.py` (Digital Twin)

El simulador es el componente de mayor complejidad técnica, diseñado para actuar como un "espejo dinámico" del vehículo real. Implementa el modelo de física **`DELAY_STEER_ACC_GEARED`** de Autoware Universe con las siguientes características:

### A. Núcleo de Física y Dinámica
*   **Cinemática de Ackermann**: A diferencia de los modelos de punto masa, este simulador calcula el `yawRate` (guiñada) como una función no lineal del ángulo de la rueda y la velocidad, respetando la geometría del Ioniq 5.
*   **Integración Numérica Estándar (Euler)**: 
    *   Utiliza un algoritmo de **integración de Euler** para resolver el sistema de ecuaciones diferenciales en tiempo real ($dt=0.01s$). 
    *   Este método prioriza la velocidad de ejecución y la simplicidad computacional, proporcionando una respuesta inmediata necesaria para la validación de la lógica de control en entornos de simulación sincronizados.
*   **Dinámica de Actuadores**: Implementa funciones de transferencia para la dirección, mientras que la aceleración se acopla directamente al vector de estado tras el retardo, simulando la respuesta longitudinal de un vehículo eléctrico de alta potencia.

### B. Gestión de Latencia y Retrasos (Delay Modeling)
*   **Buffer de Actuación**: Mediante el uso de colas de datos (`collections.deque`), el simulador introduce un retraso artificial configurable (0.1s) entre la recepción de la orden y su ejecución física. 
*   Esto es crítico para validar que el controlador de Autoware es capaz de compensar el retardo intrínseco de la red CAN y los actuadores mecánicos.

### C. Arquitectura de Sincronización Híbrida
El simulador opera en una topología de red dual para maximizar la compatibilidad:
1.  **Direct ZMQ Sync**: Se suscribe directamente al puerto `5555` del Mock/Autoware para capturar la intención de la marcha (`gear`) de forma instantánea, garantizando que la física del coche se bloquee inmediatamente en `PARK`.
2.  **Cereal Bus Integration**: 
    *   **Entrada**: Escucha el mensaje `carControl` del bus nativo de Openpilot para obtener los comandos de aceleración y dirección procesados.
    *   **Salida**: Publica `carState` y `selfdriveState`, inyectando la telemetría calculada (velocidad, ángulo, sensores de intervención) de vuelta al ecosistema Openpilot.

*   **Lógica de Transmisión (Geared)**: El modelo físico está acoplado al estado de la marcha. Si el vehículo está en `PARK` o `NEUTRAL`, el motor de física bloquea la aceleración, emulando el comportamiento mecánico real.

---

## 9. Modelo de Física: `DELAY_STEER_ACC_GEARED`

El simulador implementa el modelo de fidelidad media de Autoware Universe, el cual se compone de cuatro pilares fundamentales:

1.  **Ackermann (Bicicleta Cinemática)**: 
    *   Es el modelo base de movimiento. Calcula la trayectoria basándose en la distancia entre ejes (2.97m para el Ioniq 5) y el ángulo de giro de las ruedas.
    *   $\dot{\psi} = (V \cdot \tan(\delta)) / L$ (donde $\psi$ es el yaw, $V$ la velocidad, $\delta$ el ángulo de rueda y $L$ el wheelbase).
2.  **DELAY (Modelado de Retraso)**:
    *   Simula que el vehículo no responde instantáneamente a las órdenes.
    *   **steer_time_delay**: Tiempo que tarda la señal en viajar por el bus CAN ($0.1s$).
    *   **steer_time_constant**: Inercia del motor de dirección asistida.
3.  **STEER_ACC (Inercia de Actuación)**:
    *   El movimiento no se calcula directamente desde la velocidad solicitada, sino a partir de la **aceleración pedida**. Esto simula la masa del vehículo ($1948kg$) y la incapacidad de cambiar de velocidad de forma infinita.
4.  **GEARED (Restricciones de Transmisión)**:
    *   Introduce la lógica de la caja de cambios en el motor de física.
    *   Si el coche está en `DRIVE` y la velocidad es negativa, o si está en `PARK`, el sistema fuerza un estado de detención mecánica (`setStopState`), impidiendo movimientos físicamente imposibles en un entorno real.

---

## 10. Detalles de Implementación: `mock_autoware.py` (Validation Tool)

Este componente es la pieza clave para la validación del sistema sin necesidad de una pila completa de Autoware Universe instalada. Actúa como el "Cerebro Externo" y el panel de instrumentos del desarrollador.

*   **Arquitectura Multi-hilo**: Utiliza `threading` para gestionar simultáneamente dos flujos de datos críticos:
    *   **Emisor de Comandos (`command_sender`)**: Genera tramas de control a 20Hz (frecuencia estándar de planificación en Autoware). Envía un JSON consolidado que incluye la intención cinemática (aceleración, giro), el estado de la transmisión y la señalización lumínica.
    *   **Receptor de Feedback (`feedback_receiver`)**: Actúa como un nodo de diagnóstico. Captura los reportes del vehículo y los procesa para su visualización.
*   **Monitor Visual**: Implementa una interfaz de consola dinámica que se refresca a 2Hz. Proporciona una lectura clara de:
    *   Telemetría real ($m/s$ y $rad/s$).
    *   Estado confirmado de la marcha y luces.
    *   Presión física detectada en los pedales (Feedback de actuadores).
*   **Sincronización ZMQ (Bind PUB)**: En la topología de red, este script actúa como el servidor de comandos (`BIND` en el puerto 5555), lo que permite que múltiples clientes (Simulador y Actuador) se suscriban de forma sincronizada a las órdenes del planificador.

---

## 11. Despliegue en Vehículo Real (Hardware Mode)

Cuando el sistema se conecta a un vehículo real (Hyundai Ioniq 5 con hardware Panda), el pipeline se simplifica al eliminar la capa de simulación. En este modo, el coche físico es quien proporciona la telemetría y recibe las órdenes.

### ¿Qué cambia?
*   **Sin `openpilot_sim.py`**: El simulador de física ya no es necesario. Los mensajes `carState` que antes generaba el script ahora son publicados por el proceso `boardd` de Openpilot en tiempo real desde el bus CAN.
*   **Control Real**: El mensaje `carControl` generado por `autowared.py` es capturado por el Panda y traducido a señales eléctricas para los motores de dirección y frenado del coche.

### Cómo ejecutarlo en el vehículo:
Para operar con el hardware real, se debe seguir el siguiente procedimiento de lanzamiento distribuido:

#### Paso 1: Abrir terminal para Openpilot (PC2)
En el ordenador conectado al coche (PC2), ejecute los scripts de actuación y feedback:
```bash
cd /home/gcordova/Escritorio/openpilot
export PYTHONPATH=$PYTHONPATH:.
uv run python3 tools/autoware/openpilot_sim.py &
uv run python3 tools/autoware/autoware_feedback.py &
uv run python3 tools/autoware/autowared.py
```

#### Paso 2: Abrir terminal para Autoware (PC1)
En el ordenador que ejecuta el cerebro de Autoware (PC1):
```bash
xhost +local:docker
cd /home/gcordova/kalipso_autoware
docker-compose up
```

Este procedimiento garantiza que el lazo de control se cierre correctamente entre ambos sistemas. Al finalizar con `Ctrl + C`, todos los servicios se detendrán de forma segura.


### Flujo de Datos en Hardware:
> **Autoware** $\to$ `ZMQ:5555` $\to$ **autowared.py** $\to$ `carControl` $\to$ **Panda** $\to$ **CAN BUS (Ioniq 5)** $\to$ **Panda** $\to$ `carState` $\to$ **autoware_feedback.py** $\to$ `ZMQ:5556` $\to$ **Autoware**

---

## 12. Configuración de Red (ZMQ Topology)

El sistema utiliza una topología en estrella para garantizar la mínima latencia:
*   **Comandos (Puerto 5555)**: El emisor (Mock/Autoware) hace `BIND PUB`. El simulador y el actuador hacen `CONNECT SUB`.
*   **Feedback (Puerto 5556)**: El reportador publica el estado del bus CAN en formato JSON estandarizado para Autoware Universe.
