import sys
import threading
from PySide6 import QtWidgets
from simulator import Simulator
from robot import Robot
from input import Input
from plotter import Plotter

LISTENING_IP = "127.0.0.1"
LISTENING_PORT = 12345

def main():
    print("=== Gravity ===")

    app = QtWidgets.QApplication(sys.argv)
    
    # tous les objets sauf Input peuvent être interrompues par ces deux events
    exit_event = threading.Event()
    emergency_stop = threading.Event()

    # Input reçoit les commandes par OSC
    input = Input(
        LISTENING_IP,
        LISTENING_PORT
    )

    # Odrive communique avec la carte Odrive par CAN
    # Simulator le remplace en simulant la dynamique du mobile
    odrive = Simulator(
        exit_event,
        emergency_stop
    )

    # Robot traite les commandes d'Input pour piloter les moteurs
    # en fonction de la géométrie donnée par la calibration
    robot = Robot(
        "./calibration.csv",
        odrive,
        input,
        exit_event,
        emergency_stop
    )

    # Plotter donne une visualisation 3D des calculs de Robot
    # et permet de recevoir des commandes clavier
    plotter = Plotter(
        robot,
        exit_event,
        emergency_stop
    )

    # Création des threads
    threads = [
        threading.Thread(
            target=input.run,
            name="Input",
            daemon=False
        ),
        threading.Thread(
            target=odrive.run,
            name="CAN",
            daemon=False
        ),
        threading.Thread(
            target=robot.run,
            name="Robot",
            daemon=False
        )
    ]

    try:
        print("start threads")
        # Démarrer tous les threads        
        for thread in threads:
            thread.start()
        plotter.show() # Plotter est un QMainWindow

        # Attendre le code d'exit
        exit_code = app.exec()

    finally:
        # Sortir des boucles while
        print("EXIT code = ", exit_code)
        exit_event.set()

        # Arrêt du serveur OSC
        input.close()

        # Attendre la fermeture des threads
        for thread in threads:
            thread.join(timeout=2)

        # Vérification
        for thread in threads:
            if thread.is_alive():
                print(f"ATTENTION : {thread.name} ne s'est pas arrêté !")

        # Libération des ressources
        input.close()
        odrive.close()

    return exit_code


if __name__ == "__main__":
    sys.exit(main())