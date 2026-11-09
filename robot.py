import csv
import threading
import time
import numpy as np
from scipy.optimize import least_squares
from utils import FPSManager

# Cette classe calcule les commmandes moteur en fonction des inputs 
# et de la géométrie décrite dans calibration.csv
# elle fournit les longeurs données par Odrive et la cinématique inverse
A_id = 1
B_id = 3
C_id = 2
RA = 0.2
RB = 0.2
RC = 0.2

class Robot():
    def __init__(self, path, odrive, input_osc, exit_event, emergency_stop):

        self.odrive = odrive
        self.input = input_osc

        self.exit_event = exit_event
        self.emergency_stop = emergency_stop
        
        self.data_lock = threading.Lock()
        self.fps = FPSManager("Robot", 200)
        
        self._current_lengths = [None, None, None]
        self.load_geometry(path)


    def load_geometry(self, path):
        # Chargement des mesures de calibration
        geometry = {}
        with open(path, "r", newline="") as f:
            reader = csv.DictReader(f)
            for row in reader:
                variable = row["variable"]
                try:
                    valeur = float(row["value"])
                except:
                    valeur = row["value"]
                geometry[variable] = valeur

        if not set(geometry.keys()) >= set(["l_AB", "l_BC", "l_CA", "h_A", "h_B", "h_C"]):
            print("")
            print("=== ERREUR calibration.csv ne contient pas toutes les variables")
            print(set(geometry.keys()))
            self.emergency_stop.set()
        print("calibration data:")
        for key in geometry.keys():
            print("\t", key, "\t", geometry[key])

        hA = geometry["h_A"]
        hB = geometry["h_B"]
        hC = geometry["h_C"]
        self.AB = geometry["l_AB"]
        self.BC = geometry["l_BC"]
        self.AC = geometry["l_CA"]
        
        # définition de A, B, C
        self.A = np.array([0.0, 0.0, hA])

        yB = np.sqrt(self.AB**2 - hB**2)
        self.B = np.array([0.0, self.AB, hB])

        self.yC = (
            self.AC**2 - hC**2
            + yB**2 + (hC - hB)**2
            - self.BC**2
        ) / (2 * yB)

        self.xC = np.sqrt(self.AC**2 - hC**2 - self.yC**2)

        self.C = np.array([self.xC, self.yC, hC])

        print("")
        print("erreur sur AB:", self.AB - np.linalg.norm(self.B - self.A)) 
        print("erreur sur BC:",  self.BC - np.linalg.norm(self.B - self.C))
        print("erreur sur BC:", self.AC - np.linalg.norm(self.A - self.C))
        print("")


        # Débruitage de la géométrie par moindres carrés
        # On pose A [0, 0, hA] et xB = 0
        # Le problème est juste déterminé, il faudrait une mesure supplémentaire

        sigma_dist=0.1 # ecart-type estimé sur les distances
        sigma_height=0.2 # ecart-type estimé sur les hauteurs
        def residuals(p):
            zA, yB, zB, xC, yC, zC = p 

            A = np.array([0., 0., zA])
            B = np.array([0., yB, zB])
            C = np.array([xC, yC, zC])

            return np.array([
                (np.linalg.norm(B - A) - self.AB) / sigma_dist,
                (np.linalg.norm(C - B) - self.BC) / sigma_dist,
                (np.linalg.norm(C - A) - self.AC) / sigma_dist,
                (zA - hA) / sigma_height,
                (zB - hB) / sigma_height,
                (zC - hC) / sigma_height,
            ])

        result = least_squares(residuals, [
            hA,
            np.sqrt(self.AB**2 - (hB-hA)**2), # yB
            hB,
            np.sqrt(self.AC**2 - hC**2 - self.yC**2), # xC
            (self.AC**2 - hC**2 + yB**2 + (hC - hB)**2 - self.BC**2 ) / (2 * yB), # yC
            hC
        ])
        zA, yB, zB, xC, yC, zC = result.x

        self.A = np.array([0., 0., zA])
        self.B = np.array([0., yB, zB])
        self.C = np.array([xC, yC, zC])
        
        print("après débruitage")
        print("erreur sur AB:", self.AB - np.linalg.norm(self.B - self.A)) 
        print("erreur sur BC:",  self.BC - np.linalg.norm(self.B - self.C))
        print("erreur sur BC:", self.AC - np.linalg.norm(self.A - self.C))
        print("")

        # repère du grill et matrice de passage
        ex = (self.B - self.A)/self.AB

        ey = self.C - self.A
        ey -= np.dot(ey, ex) * ex
        ey /= np.linalg.norm(ey)

        ez = np.cross(ex, ey)

        self.P = np.eye(4)
        self.P[:3, :3] = np.column_stack((ex, ey, ez))
        self.P[:3, 3] = self.A

    # -----------------------------------------
    # Getters
    # -----------------------------------------
        
    def get_lengths(self):
        with self.data_lock:
            result = self._current_lengths.copy()
        return result
    
    def get_position(self):
        lA, lB, lC = self.get_lengths()

        x = (self.AB **2 + lA**2 - lB**2) / (2* self.AB)
        y = (lA**2- lC**2 + self.xC**2 + self.yC**2 - 2 * x*self.xC) / (2 *self.yC)
        z2 = lA**2 - x**2 - y**2
        if z2 < 0 :
            print("ERROR : z² négatif !")
            print("x, y, z2:", x, y, z2)
            print("lA, lB, lC:", lA, lB, lC)
            # 
            return [0,0,0]
        z = np.sqrt(z2)

        # TODO check if AM, BM, CM match lA, lB, lC

        # conversion dans le repère du sol
        return (self.P @ [x, y, z, 1])[:3]

    # -----------------------------------------
    # Boucle principale
    # -----------------------------------------
        
    def run(self):

        while not self.exit_event.is_set():
            self.fps.loop_start()

            if self.emergency_stop.is_set():
                break

            # Mise à jour des longueurs, réarrangées en [A, B, C]
            # estimates = odrive.getNewEstimates()
            x = 5 + 15*np.cos(time.time())
            y = 5 #+ 10*np.cos(time.time()*1.2)
            z = 5 #+ 5*np.cos(time.time()*0.45)
            estimates = {
                A_id:float(np.sqrt(x**2 + y**2 + z**2)), 
                B_id:float(np.sqrt((x-self.AB)**2 + y**2 + z**2)), 
                C_id:float(np.sqrt((x-self.xC)**2 + (y-self.yC)**2 + z**2))
            }

            for index, id in enumerate([A_id, B_id, C_id]):
                if estimates[id] is not None:
                    self._current_lengths[index] = estimates[id]
                else:
                    print(id, "length is None at", time.monotonic())
                    
            # Récupération de la dernière consigne
            setpoints = self.input.get_setpoints()

            for (command, index), args in setpoints.items():
                print(index, command, args)


            # Traitement des commandes ponctuelles
            while True:
                event = self.input.get_event()

                if event is None:
                    break

                command, args = event
                print(command)

            # Régulation temporelle
            self.fps.loop_end()
