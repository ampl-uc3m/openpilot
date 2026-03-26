#!/usr/bin/env python3
import zmq
import json
import time
import os
import numpy as np
from cereal import messaging, car
from openpilot.common.realtime import Ratekeeper, DT_CTRL

def main():
    params_path = os.path.join(os.path.dirname(__file__), 'vehicle_params.json')
    with open(params_path, 'r') as f:
        v_params = json.load(f)['vehicle']
    
    context = zmq.Context()
    pub = context.socket(zmq.PUB)
    pub.bind("tcp://*:5556")

    sm = messaging.SubMaster(['carState', 'selfdriveState'], frequency=1./DT_CTRL)
    rk = Ratekeeper(100)

    print(f"Autoware Feedback Bridge ({v_params['name']}): Iniciado (Handshake de Luces Activo)")

    try:
        while True:
            sm.update(0)
            cs = sm['carState']
            enabled = sm['selfdriveState'].enabled
            ratio = v_params['steering_ratio']
            
            gear_str = str(cs.gearShifter).lower()
            autoware_gear = 1 # Neutral/Unknown por defecto
            
            # Mapeo Robusto para Handshake de Seguridad
            if 'drive' in gear_str or 'd' in gear_str or 'low' in gear_str or 'sport' in gear_str: 
                autoware_gear = 2  # DRIVE (Crucial para ENGAGE)
            elif 'reverse' in gear_str or 'r' in gear_str: 
                autoware_gear = 20 # REVERSE
            elif 'park' in gear_str or 'p' in gear_str: 
                autoware_gear = 22 # PARK
            elif 'neutral' in gear_str or 'n' in gear_str:
                autoware_gear = 1  # NEUTRAL (Autoware puede tolerar esto en parado, pero prefiere PARK)

            turn_indicators = 1
            if cs.leftBlinker: turn_indicators = 2
            elif cs.rightBlinker: turn_indicators = 3
            
            hazard_lights = 2 if (cs.leftBlinker and cs.rightBlinker) else 1

            feedback = {
                "vehicle_speed": float(cs.vEgo),
                "current_steering": float(np.deg2rad(cs.steeringAngleDeg / ratio)),
                "gear": autoware_gear,
                "turn_indicators": turn_indicators,
                "hazard_lights": hazard_lights,
                "enabled": bool(enabled),
                "intervention": {
                    "steering": bool(cs.steeringPressed),
                    "gas": bool(cs.gasPressed),
                    "brake": bool(cs.brakePressed)
                },
                "timestamp": time.time()
            }
            
            try:
                pub.send_string(f"feedback {json.dumps(feedback)}")
            except zmq.Error as e:
                print(f"[FEEDBACK] Error ZMQ enviando datos: {e}")

            if rk.frame % 100 == 0:
                print(f"[FEEDBACK] Vel: {cs.vEgo:.2f} | Gear: {autoware_gear} | Turn: {turn_indicators} | Hazard: {hazard_lights}", flush=True)

            rk.keep_time()
    except KeyboardInterrupt:
        print("\n[FEEDBACK] Interrupción detectada. Cerrando bridge...")
    finally:
        pub.close()
        context.term()
        print("[FEEDBACK] Sockets liberados. Adiós.")

if __name__ == "__main__":
    main()
