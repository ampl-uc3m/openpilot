#!/usr/bin/env python3
import zmq
import json
import os
import time
import numpy as np
from cereal import messaging, car
from openpilot.common.realtime import DT_CTRL, Ratekeeper
from openpilot.common.params import Params

class AutowareActuator:
    def __init__(self):
        params_path = os.path.join(os.path.dirname(__file__), 'vehicle_params.json')
        with open(params_path, 'r') as f:
            self.v_params = json.load(f)['vehicle']
            
        self.context = zmq.Context()
        self.sub = self.context.socket(zmq.SUB)
        self.sub.connect("tcp://localhost:5555")
        self.sub.setsockopt_string(zmq.SUBSCRIBE, "")

        self.pm = messaging.PubMaster(['carControl', 'controlsState'])
        self.sm = messaging.SubMaster(['carState', 'selfdriveState'], frequency=1. / DT_CTRL)
        
        Params().put_bool('JoystickDebugMode', True)
        self.latest_cmd = None

    def parse_autoware_json(self):
        try:
            if self.sub.poll(20): 
                msg = self.sub.recv_string()
                if msg.startswith("control "):
                    self.latest_cmd = json.loads(msg[8:])
                    return True
            return False
        except Exception as e:
            print(f"Error decodificando comando Autoware: {e}")
        return False

    def execute(self):
        self.sm.update(0)
        cc_msg = messaging.new_message('carControl')
        CC = cc_msg.carControl
        CC.enabled = self.sm['selfdriveState'].enabled
        
        if not self.latest_cmd or not CC.enabled:
            CC.actuators.accel = -2.0 
            CC.actuators.longControlState = 'stopping'
            self.pm.send('carControl', cc_msg)
            return

        ctrl = self.latest_cmd.get("control", {})
        act = self.latest_cmd.get("actuation", {})

        if act.get("accel_cmd", 0) > 0 or act.get("brake_cmd", 0) > 0:
            accel = float(act.get("accel_cmd", 0.0) * 2.0 - act.get("brake_cmd", 0.0) * 4.0)
            steer = float(act.get("steer_cmd", 0.0) * 500.0)
        else:
            if ctrl.get("is_defined_acceleration", True):
                accel = float(ctrl.get("acceleration", 0.0))
            else:
                target_v = float(ctrl.get("velocity", 0.0))
                current_v = self.sm['carState'].vEgo
                accel = (target_v - current_v) * 0.5 
            
            steer = float(np.rad2deg(ctrl.get("steering_tire_angle", 0.0)) * self.v_params['steering_ratio'])

        CC.actuators.accel = accel
        CC.actuators.steeringAngleDeg = steer
        CC.actuators.longControlState = car.CarControl.Actuators.LongControlState.pid
        
        # Mapeo de Intermitentes
        turn = int(self.latest_cmd.get("turn_indicators", 1))
        CC.leftBlinker = (turn == 2)
        CC.rightBlinker = (turn == 3)

        # Luces de Emergencia
        hazard = int(self.latest_cmd.get("hazard_lights", 1))
        if hazard == 2:
            CC.leftBlinker = CC.rightBlinker = True

        # Handshake de Marcha (Simulado/Real)
        # Autoware espera que si pide DRIVE (2), el coche responda estando en DRIVE.
        # Si OpenPilot soporta cambio de marcha por software, esto lo activaría.
        gear_cmd = int(self.latest_cmd.get("gear", 0))
        if gear_cmd >= 2 and gear_cmd <= 19: # Rango de marchas hacia adelante (DRIVE)
             # En muchos coches OP no cambia la marcha física, pero mantenemos el estado
             # para consistencia interna si fuera necesario.
             pass 
        elif gear_cmd == 20 or gear_cmd == 21: # REVERSE
             pass
        elif gear_cmd == 22: # PARK
             pass

        self.pm.send('carControl', cc_msg)

def main():
    actuator = AutowareActuator()
    rk = Ratekeeper(100)
    print("Autoware Actuator Daemon: Funcionando a 100Hz (Handshake de Luces Activo)")
    
    try:
        while True:
            actuator.parse_autoware_json()
            actuator.execute()
            rk.keep_time()
    except KeyboardInterrupt:
        print("\n[ACTUATOR] Interrupción detectada. Deteniendo actuadores...")
    finally:
        actuator.sub.close()
        actuator.context.term()
        print("[ACTUATOR] Sockets liberados.")

if __name__ == "__main__":
    main()
