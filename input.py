import threading
from queue import Queue, Empty
from pythonosc.dispatcher import Dispatcher
from pythonosc import osc_server


class Input:

    def __init__(self, listening_ip, listening_port):

        # Dernières consignes continues, indexées par (type, moteur)
        self.setpoints = {}

        # Commandes ponctuelles à conserver dans l'ordre
        self.events = Queue()

        self.data_lock = threading.Lock()

        dispatcher = Dispatcher()

        dispatcher.map("/pos", self._on_pos)
        dispatcher.map("/vel", self._on_vel)
        dispatcher.map("/3d", self._on_3d)
        dispatcher.map("/torque", self._on_torque)

        dispatcher.map("/clear", self._on_clear)
        dispatcher.map("/reset", self._on_reset)
        dispatcher.map("/calibrate", self._on_calibrate)

        # Serveur OSC séquentiel
        self.server = osc_server.OSCUDPServer(
            (listening_ip, listening_port),
            dispatcher
        )

    # -----------------------------------------
    # Démarrage et arrêt
    # -----------------------------------------
        
    def run(self):
        print("Serving on {}".format(self.server.server_address))
        self.server.serve_forever(poll_interval=0.1)

    def close(self):
        self.server.shutdown()
        self.server.server_close()

    # -----------------------------------------
    # Getters des commandes stockées
    # -----------------------------------------

    def get_setpoints(self):
        with self.data_lock:
            result = self.setpoints.copy()
            self.setpoints.clear()

        return result

    def get_event(self):
        try:
            return self.events.get_nowait()
        except Empty:
            return None

    # -----------------------------------------
    # Consignes continues : seule la dernière compte pour chaque (command, index) 
    # -----------------------------------------

    def _setpoint(self, command, args):
        index = args[0]

        with self.data_lock:
            self.setpoints[(command, index)] = args

    def _on_pos(self, address, *args):
        self._setpoint("pos", args)

    def _on_vel(self, address, *args):
        self._setpoint("vel", args)

    def _on_3d(self, address, *args):
        self._setpoint("3d", args)

    def _on_torque(self, address, *args):
        self._setpoint("torque", args)

    # -----------------------------------------
    # Commandes ponctuelles : FIFO
    # -----------------------------------------

    def _on_clear(self, address, *args):
        self.events.put(("clear", args))

    def _on_reset(self, address, *args):
        self.events.put(("reset", args))

    def _on_calibrate(self, address, *args):
        self.events.put(("calibrate", args))
