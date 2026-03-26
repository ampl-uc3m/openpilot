#!/usr/bin/env python3
import zmq
import json
import time
import threading

def command_sender():
    """Hilo encargado de emular al Planificador de Autoware Universe."""
    context = zmq.Context()
    socket = context.socket(zmq.PUB)
    # 1. Configuración de Red: El mock es el nodo maestro de comandos (BIND)
    # Publica en el puerto 5555 para que el Actuador y el Simulador lo escuchen
    socket.bind("tcp://*:5555")
    
    print("[MOCK] Publicando comandos Autoware (20Hz) en puerto 5555...")
    
    while True:
        # 2. Generación de la trama de control estándar de Autoware
        cmd = {
            "control": {
                "velocity": 10.0,             # Velocidad objetivo: 36 km/h
                "acceleration": 1.0,           # Aceleración solicitada: 1 m/s^2
                "steering_tire_angle": 0.15,   # Ángulo de rueda: ~8.6 grados (izq)
                "is_defined_acceleration": True
            },
            "gear": 2,             # Misión: Establecer marcha DRIVE
            "turn_indicators": 2,  # Señalización: Intermitente IZQUIERDO
            "hazard_lights": 1,    # Luces de emergencia: OFF
            "timestamp": time.time()
        }
        # 3. Serialización y despacho a 20Hz (frecuencia típica de ROS 2 en control)
        socket.send_string(json.dumps(cmd))
        time.sleep(0.05)

def feedback_receiver():
    """Hilo encargado de emular el nodo de diagnóstico y monitorización de Autoware."""
    context = zmq.Context()
    socket = context.socket(zmq.SUB)
    # 4. Suscripción a la telemetría del vehículo (Feedback Bridge)
    socket.connect("tcp://localhost:5556")
    socket.setsockopt_string(zmq.SUBSCRIBE, "feedback")
    
    print("[MOCK] Escuchando reporte de vehículo (Feedback)...")
    
    while True:
        try:
            # 5. Captura y decodificación de la telemetría del bus CAN/Openpilot
            message = socket.recv_string()
            topic, data_str = message.split(" ", 1)
            data = json.loads(data_str)
            
            # 6. Interfaz de Monitorización (Panel de Instrumentos)
            # Limpia la consola para crear un efecto de pantalla dinámica
            print("\033[H\033[J") 
            print("--- MOCK AUTOWARE: MONITOR DE VEHÍCULO (IONIQ 5) ---")
            
            v = data["velocity_report"]
            print(f"VELOCIDAD: {v['longitudinal_velocity']:>5.2f} m/s | Yaw: {v['heading_rate']:>5.2f} rad/s")
            
            s = data["steering_report"]
            print(f"DIRECCIÓN: {s['steering_tire_angle']:>5.2f} rad (Rueda)")
            
            g = data["gear_report"]
            print(f"MARCHA: {g['report']} (2=DRIVE, 20=REV, 22=PARK)")
            
            t = data["turn_indicators_report"]
            print(f"LUCES: {t['report']} (2=LEFT, 3=RIGHT)")
            
            a = data["actuation_status"]
            print(f"PEDALES: Gas {a['accel_status']:>4.2f} | Freno {a['brake_status']:>4.2f}")
            
            print(f"TIMESTAMP: {data['timestamp']}")
            print("------------------------------------------")
            
            # Refresco visual a 2Hz para facilitar la lectura humana
            time.sleep(0.5) 
        except Exception as e:
            print(f"Error en el receptor de feedback: {e}")

if __name__ == "__main__":
    # 7. Ejecución Concurrente:
    # Lanza el emisor en un hilo de fondo (daemon) y el receptor en primer plano
    threading.Thread(target=command_sender, daemon=True).start()
    feedback_receiver()
