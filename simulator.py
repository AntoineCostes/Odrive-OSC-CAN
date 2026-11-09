# moteurs.py

import threading
import time


class Simulator:
    def __init__(self, exit_event, emergency_stop):

        self.exit_event = exit_event
        self.emergency_stop = emergency_stop

        self.data_lock = threading.Lock()

    def close(self):
        print("stop motors & close CAN")

    def run(self):
        while not self.exit_event.is_set():
            time.sleep(0.001) # let other threads breathe

            # Réception CAN
            self.receive_can()

            # Mise à jour des états
            self.update_state()

            # Sécurité prioritaire
            if self.emergency_stop.is_set():
                self.send_motor_stop()
                continue

            # Récupération de la dernière commande
            # command = self.command_queue.get_latest()

            # if command is not None:
            #     self.send_can_command(command)

    def set_command(self, command):
        if not self.emergency_stop.is_set():
            self.command_queue.put(command)

    def stop(self):
        self.emergency_stop.set()

    def receive_can(self):
        pass

    def update_state(self):
        pass

    def send_can_command(self, command):
        pass

    def send_motor_stop(self):
        print("STOP MOTEURS")
        pass