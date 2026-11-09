import time

class FPSManager:
    def __init__(self, name, target_fps, print_wait=False):
        self.period = 1.0 / target_fps
        self.name = name
        self.print_wait = print_wait

        self.next_start = None
        self.cycle_start = None

    def loop_start(self):
        now = time.perf_counter()

        if self.next_start is not None:
            delay = self.next_start - now

            if delay > 0:
                if self.print_wait:
                    print(f"[{self.name} FPS] wait")
                time.sleep(delay)
                now = time.perf_counter()
            else:
                lateness = -delay
                print(
                    f"[{self.name} FPS] : "
                    f"retard de {lateness * 1000:.2f} ms",
                    flush=True
                )

            # Conserve la cadence théorique sans accumuler de dérive.
            self.next_start += self.period

            # Si plusieurs périodes ont été manquées, saute les cycles.
            while self.next_start <= now:
                self.next_start += self.period

        else:
            # Première itération
            self.next_start = now + self.period

        self.cycle_start = time.perf_counter()

    def loop_end(self):
        if self.cycle_start is None:
            raise RuntimeError("FPSMonitor.end() appelé sans start()")

        duration = time.perf_counter() - self.cycle_start

        if duration > self.period:
            print(
                f"[{self.name} FPS] : "
                f"exécution trop longue : {duration * 1000:.2f} ms "
                f"(budget : {self.period * 1000:.2f} ms)",
                flush=True
            )

        self.cycle_start = None